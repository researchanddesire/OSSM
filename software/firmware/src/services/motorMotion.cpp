#include "motorMotion.h"

#include <Arduino.h>
#include <atomic>

#include "drawn_waveform.h"
#include "ossm/state/calibration.h"
#include "services/bench_stop.h"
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
    int8_t setSpeedInHz(uint32_t value) override { return pulse_->setSpeedInHz(value); }
    int8_t setAcceleration(int32_t value) override { return pulse_->setAcceleration(value); }
    uint32_t getAcceleration() override { return pulse_->getAcceleration(); }
    uint32_t getSpeedInMilliHz() override { return pulse_->getSpeedInMilliHz(); }
    void applySpeedAcceleration() override { pulse_->applySpeedAcceleration(); }
    int8_t moveTo(int32_t logical, bool blocking = false) override {
        const bool moves = pulse_->getPositionAfterCommandsCompleted() != logical;
        const auto result = static_cast<int8_t>(pulse_->moveTo(logical, blocking));
        if (result == 0 && moves) needsPulseRamp_ = false;
        return result;
    }
    // Asks for the owner under the lock that every stop takes: a stop that came
    // first refuses this target, and one that comes later stops it.
    int8_t moveToForOwner(int32_t logical, uint64_t revision, bool (*validator)(uint64_t),
                          bool blocking = false) override {
        if (validator == nullptr) return moveTo(logical, blocking);
        const bool fresh = pulse_->isQueueRunning() && pulse_->targetPos() != logical;
        if (bench_stop::today) {
            const int8_t given = validator(revision) ? moveTo(logical, blocking) : -1;
            if (given == 0) bench_stop::targetGiven(logical, fresh);
            return given;
        }
        int8_t result = -1;
        runMotorPatternCommand(revision, [&] {
            if (validator(revision)) result = moveTo(logical);
            return result == 0;
        });
        if (result == 0) bench_stop::targetGiven(logical, fresh);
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
        else if (bench_stop::today) {
            if (pulse_->isQueueRunning() || !pulse_->isQueueEmpty()) pulse_->forceStop();
            else pulse_->forceStopAndNewPosition(pulse_->getCurrentPosition());
            needsPulseRamp_ = true;
        }
        else drawn_pattern::stopPulseRamp(*pulse_);
        if (bench_stop::today) return;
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
    void stopPulsesNow() {
        // The ESP32 RMT counter can omit the currently executing command.
        // An emergency abort must flush right now; re-home before using its
        // estimate for another pattern. Normal stops drain to an exact count.
        const bool unstarted = pulseQueue_.filling();
        if (!unstarted && pulse_->isRunning()) calibration.isHomed = false;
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
};
OssmMotionAxis axis;
}  // namespace

MotionAxis *initializeMotorMotion(FastAccelStepper *pulseStepper) {
    pulseEngine = pulseStepper;
    axis.begin(pulseStepper);
    return &axis;
}

FastAccelStepper *getMotorPulseStepper() { return pulseEngine; }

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
