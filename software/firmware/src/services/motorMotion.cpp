#include "motorMotion.h"

#include <Arduino.h>
#include <atomic>

#include "drawn_waveform.h"
#include "fast_code.h"
#include "planned_acceleration.h"
#include "ossm/state/calibration.h"
#include "services/driveGuard.h"
#include "services/motorSafety.h"

namespace {
static_assert(drawn_pattern::pulseQueueFrames + 2 < QUEUE_LEN,
              "Pattern lookahead must leave room for the FAS direction guard");
FastAccelStepper *pulseEngine = nullptr;

// FastAccelStepper with the drawn pattern's pulse queue: timed frames feed the
// queue directly, and a stop either drains them or flushes them at once.
class OssmMotionAxis final : public MotionAxis {
public:
    void begin(FastAccelStepper *pulse) { pulse_ = pulse; }
    void setDirectionPin(uint8_t pin, bool high = true) override { pulse_->setDirectionPin(pin, high); }
    bool directionPinHighCountsUp() override { return pulse_->directionPinHighCountsUp(); }
    void setEnablePin(uint8_t pin, bool low = true) override { pulse_->setEnablePin(pin, low); }
    void setAutoEnable(bool value) override { pulse_->setAutoEnable(value); }
    // GPIO writes only: the safety service may call these under its lock.
    bool enableOutputs() override { return pulse_->enableOutputs(); }
    bool disableOutputs() override { return pulse_->disableOutputs(); }
    // While a play mode runs, the drive guard (services/driveGuard.h) holds
    // every move under its speed ceiling and scales its acceleration; the
    // values asked for are kept, so the next move puts them back the moment
    // the guard lets go.
    int8_t setSpeedInHz(uint32_t value) override {
        wantedSpeedHz_ = value;
        const uint32_t guarded = drive_guard::clampSpeedHz(value, driveGuard::speedCeilingHz());
        guardedSpeedHz_ = guarded;
        // Warm Up Mode's lead limit (services/leadLimit.h) may hold the pulses
        // slower than this while the carriage is behind.
        const uint32_t lead = leadLimitHz_.load();
        const bool held = lead != 0 && lead < guarded;
        const auto result = pulse_->setSpeedInHz(held ? lead : guarded);
        if (result == 0) appliedLeadHz_ = held ? lead : 0;
        return result;
    }
    int8_t setAcceleration(int32_t value) override {
        wantedAcceleration_ = value;
        // A running move keeps at least the brake it was planned with; the
        // softer one is then owed to the next move from rest.
        const float share = driveGuard::accelShare();
        const int32_t given = drive_guard::accelerationForMove(
            value, share, pulse_->isRampGeneratorActive(), pulse_->getAcceleration());
        softerOwed_ = given > drive_guard::scaleAcceleration(value, share);
        return give(given);
    }
    // The Force Limit's brake against a body is never softened.
    int8_t setBrakeAcceleration(int32_t value) override {
        wantedAcceleration_ = value;
        return give(value);
    }
    // A move about to start: if the guard's limits changed since the speed
    // and acceleration were put, or a running move kept them off, put them
    // again under the limits of now.
    void applyGuardLimits() {
        const uint32_t generation = driveGuard::limitsGeneration();
        const bool owed = softerOwed_ && !pulse_->isRampGeneratorActive();
        if (generation == guardGeneration_ && !owed) return;
        guardGeneration_ = generation;
        if (wantedSpeedHz_ != 0) setSpeedInHz(wantedSpeedHz_);
        if (wantedAcceleration_ > 0) setAcceleration(wantedAcceleration_);
    }
    uint32_t getAcceleration() override {
        // What the mode asked for, before the drive guard scaled it, so a
        // caller that puts it back later does not scale it twice.
        const int32_t wanted = wantedAcceleration_.load();
        return wanted > 0 ? static_cast<uint32_t>(wanted) : pulse_->getAcceleration();
    }
    uint32_t getSpeedInMilliHz() override { return pulse_->getSpeedInMilliHz(); }
    // The brake that the running move has at least (planned_acceleration.h),
    // as it was given to the pulse library, and how fast it goes.
    uint32_t runningAcceleration() override { return planned_.value(); }
    uint32_t runningSpeedInMilliHz() override { return std::abs(pulse_->getCurrentSpeedInMilliHz()); }
    Brake runningBrake() override {
        const auto steps = static_cast<int32_t>(pulse_->stepsToStop());
        const bool down = pulse_->getCurrentSpeedInMilliHz(false) < 0;
        return {pulse_->getPositionAfterCommandsCompleted(), down ? -steps : steps};
    }
    void applySpeedAcceleration() override {
        pulse_->applySpeedAcceleration();
        planned_.moved(pulse_->getAcceleration());
    }
    // Warm Up Mode's lead limit (services/leadLimit.h): hold the running
    // pulse move at most at `hz` (0 = the mode's own speed back). The speed
    // the mode asked for is kept and returns when the limit lets go, at the
    // move's own acceleration. Never during a brake. From the esp_timer task:
    // only the pulse engine's speed is written.
    void setLeadLimitHz(uint32_t hz) {
        leadLimitHz_ = hz;
        if (pulse_ == nullptr) return;
        const uint32_t guarded = guardedSpeedHz_.load();
        if (guarded == 0) return;
        const uint32_t target = hz != 0 && hz < guarded ? hz : 0;
        const uint32_t applied = appliedLeadHz_.load();
        if (target == applied) return;
        // Small changes are not worth a new ramp; letting go always is.
        if (target != 0 && applied != 0) {
            const uint32_t diff = target > applied ? target - applied : applied - target;
            if (diff * 50 < applied && diff < 20) return;
        }
        const bool running = pulse_->isRampGeneratorActive() && !pulse_->isStopping() && !driveGuard::braking();
        if (target == 0) {
            // Always put the mode's speed back, running or not: a mode that
            // starts its next move without setting a speed must not get the
            // creep speed.
            if (pulse_->setSpeedInHz(guarded) != 0) return;
            if (running) pulse_->applySpeedAcceleration();
            appliedLeadHz_ = 0;
            return;
        }
        if (!running) return;
        if (pulse_->setSpeedInHz(target) != 0) return;
        pulse_->applySpeedAcceleration();
        appliedLeadHz_ = target;
    }
    bool leadLimited() const { return leadLimitHz_.load() != 0 || appliedLeadHz_.load() != 0; }
    uint32_t guardedSpeedHz() const { return guardedSpeedHz_.load(); }
    int8_t moveTo(int32_t logical, bool blocking = false) override {
        applyGuardLimits();
        const bool moves = pulse_->getPositionAfterCommandsCompleted() != logical;
        if (moves && drive_guard::heldBack(wantedSpeedHz_, guardedSpeedHz_, wantedAcceleration_,
                                           logical - pulse_->getCurrentPosition()))
            driveGuard::noteSlowed();
        const auto result = static_cast<int8_t>(pulse_->moveTo(logical, blocking));
        if (result == 0) planned_.moved(pulse_->getAcceleration());
        if (result == 0 && moves) needsPulseRamp_ = false;
        return result;
    }
    // Asks for the owner under the lock that every stop takes: a stop that came
    // first refuses this target, and one that comes later stops it.
    int8_t moveToForOwner(int32_t logical, uint64_t revision, bool (*validator)(uint64_t),
                          bool blocking = false) override {
        if (validator == nullptr) return moveTo(logical, blocking);
        int8_t result = -1;
        runMotorPatternCommand(revision, [&] {
            if (validator(revision)) result = moveTo(logical);
            return result == 0;
        });
        while (blocking && result == 0 && pulse_->isRunning()) vTaskDelay(1);
        return result;
    }
    drawn_pattern::FrameResult patternFrame(int32_t logical, uint64_t owner, uint16_t crossing,
                                            unsigned followingHolds, bool appendSeparateTail) {
        using drawn_pattern::Frame;
        if (!motorSafetyEventCurrent(owner) || !motorSafetyCanEnableOutputs()) return {Frame::Rejected, "guard"};
        if (primingPulse_) {
            const bool running = pulse_->isRunning();
            const auto wait = primeWait_.poll(millis(), running, pulse_->getCurrentPosition());
            if (wait.state != Frame::Accepted) return wait;
            // The prime already emitted a real step. Keep its completion
            // pending until the first raw frame is successfully queued.
        }
        if (pulse_->isRampGeneratorActive()) return {Frame::Rejected, "pulse_ramp_active"};
        using Entry = drawn_pattern::PulseQueue::Entry;
        const auto entry = pulseQueue_.entryState(*pulse_, logical, primingPulse_);
        if (entry == Entry::Busy) return {Frame::Rejected, "entry_busy"};
        if (entry == Entry::Stationary) {
            return {Frame::Accepted, nullptr, 0, drawn_pattern::FrameTiming::EntryHold};
        }
        if (needsPulseRamp_) {
            // A force stop inhibits raw writes until a finite ramp has
            // actually run. Re-prime on the first changed target.
            const auto result = static_cast<int8_t>(pulse_->moveTo(logical));
            if (result != 0) return {Frame::Rejected, "pulse_prime", result};
            primeWait_.start(logical, millis(), pulse_->getSpeedInTicks(),
                             TICKS_PER_S / 1000, pulse_->getAcceleration());
            needsPulseRamp_ = false;
            primingPulse_ = true;
            return {Frame::Retry, "pulse_priming"};
        }
        const auto result = pulseQueue_.submit<stepper_command_s>(*pulse_, logical,
            TICKS_PER_S / 1000 * drawn_pattern::pulseFrameMs, crossing, MIN_CMD_TICKS,
            static_cast<int8_t>(MOVE_TIMED_EMPTY), followingHolds, [&] {
                return motorSafetyEventCurrent(owner) && motorSafetyCanEnableOutputs();
            }, appendSeparateTail);
        if (result.state == Frame::Accepted) primingPulse_ = false;
        return result;
    }
    drawn_pattern::Park parkPattern(int32_t target, bool draining) {
        if (primingPulse_ || pulse_->isRampGeneratorActive()) return drawn_pattern::Park::Failed;
        return pulseQueue_.park(*pulse_, target, draining);
    }
    bool beginPatternStop(uint64_t owner) {
        if (!motorSafetyEventCurrent(owner)) return false;
        // Stop planning the entry ramp. Timed frames have no ramp
        // generator; their nominal lookahead is at most 20 ms.
        if (pulseQueue_.filling()) {
            stopPulsesNow();
            return false;
        }
        pulse_->stopMove();
        return true;
    }
    bool pulseRunning() { return pulse_->isRunning(); }
    void finishPatternStop() {
        if (pulse_->isRunning()) stopPulsesNow();
        else { pulseQueue_.reset(); primingPulse_ = false; }
    }
    int8_t move(int32_t delta, bool blocking = false) override {
        return static_cast<int8_t>(pulse_->move(delta, blocking));
    }
    bool isRunning() override { return pulse_->isRunning(); }
    int32_t getCurrentPosition() override { return pulse_->getCurrentPosition(); }
    void setCurrentPosition(int32_t logical) override { pulse_->setCurrentPosition(logical); }
    void stopMove() override { pulse_->stopMove(); }
    void forceStop() override {
        if (pulseQueue_.owned() || primingPulse_) stopPulsesNow();
        else drawn_pattern::stopPulseRamp(*pulse_);
        // A look on the other core that is just taking over a target can drop
        // this stop, put that target back, and with an empty queue never end.
        // That moment lasts some 10 us, and no other target waits any more: a
        // second stop holds, and in its plain form it ends the look at once.
        delayMicroseconds(100);
        drawn_pattern::stopPulseRamp(*pulse_);
        pulse_->forceStop();
        needsPulseRamp_ = true;
    }
    void forceStopAndNewPosition(int32_t logical) override {
        pulse_->forceStopAndNewPosition(logical);
        needsPulseRamp_ = true;
        pulseQueue_.reset();
        primingPulse_ = false;
    }
private:
    // Every acceleration for the pulse library goes through here, so that
    // planned_ is never below the one that a running move has.
    int8_t give(int32_t value) {
        const int8_t result = pulse_->setAcceleration(value);
        if (result == 0) planned_.set(value);
        return result;
    }
    void stopPulsesNow() {
        // The ESP32 RMT counter can omit the currently executing command.
        // An emergency abort must flush right now; re-home before using its
        // estimate for another pattern. Normal stops drain to an exact count.
        const bool unstarted = pulseQueue_.filling();
        if (!unstarted && pulse_->isRunning() && calibration.isHomed) {
            calibration.isHomed = false;
            logHomeDropped("pulses aborted mid-move (counter may have missed a step)");
        }
        pulse_->forceStopAndNewPosition(unstarted ? pulseQueue_.initialPosition() :
                                                    pulse_->getCurrentPosition());
        needsPulseRamp_ = true;
        pulseQueue_.reset();
        primingPulse_ = false;
    }
    FastAccelStepper *pulse_ = nullptr;
    drawn_pattern::PulseQueue pulseQueue_;
    drawn_pattern::PulsePrimeWait primeWait_;
    std::atomic_bool primingPulse_{false}, needsPulseRamp_{true};
    // What the mode asked for, before the drive guard's limits.
    std::atomic<uint32_t> wantedSpeedHz_{0};
    std::atomic<int32_t> wantedAcceleration_{0};
    // The mode's speed under the drive guard, the lead limit asked for, and
    // the limit the pulse engine was last given (0 = none).
    std::atomic<uint32_t> guardedSpeedHz_{0};
    std::atomic<uint32_t> leadLimitHz_{0};
    std::atomic<uint32_t> appliedLeadHz_{0};
    uint32_t guardGeneration_ = 0;
    std::atomic_bool softerOwed_{false};
    PlannedAcceleration planned_;
};
OssmMotionAxis axis;
}  // namespace

MotionAxis *initializeMotorMotion(FastAccelStepper *pulseStepper) {
    pulseEngine = pulseStepper;
    axis.begin(pulseStepper);
    return &axis;
}

FastAccelStepper *getMotorPulseStepper() { return pulseEngine; }
void setMotorLeadLimitHz(uint32_t hz) { axis.setLeadLimitHz(hz); }
// The Force Limit's timer asks for these two every 5 ms.
OSSM_FAST_CODE_WHOLE bool motorLeadLimited() { return axis.leadLimited(); }
OSSM_FAST_CODE_WHOLE uint32_t motorGuardedSpeedHz() { return axis.guardedSpeedHz(); }

bool motorPulsesPlanned() { return pulseEngine != nullptr && pulseEngine->isRampGeneratorActive(); }

drawn_pattern::FrameResult submitPatternFrame(int32_t target, uint64_t revision, uint16_t crossing,
                                           unsigned followingHolds, bool appendSeparateTail) {
    return axis.patternFrame(target, revision, crossing, followingHolds, appendSeparateTail);
}
drawn_pattern::Park parkPatternMotion(int32_t target, bool draining) {
    return axis.parkPattern(target, draining);
}
void stopPatternMotion(uint64_t owner) {
    bool drain = false;
    if (!runMotorPatternCommand(owner, [&] {
        drain = axis.beginPatternStop(owner);
        return true;
    }) || !drain) return;
    // The producer's mailbox stays locked. Leave the physical stop mutex
    // free so an emergency can revoke, cut output and flush immediately.
    const uint32_t start = millis();
    while (motorSafetyEventCurrent(owner) && axis.pulseRunning() && millis() - start < drawn_pattern::pulseStopDrainMs)
        vTaskDelay(1);
    runMotorPatternCommand(owner, [] { axis.finishPatternStop(); return true; });
}
