#include "streaming.h"
#include "drawn_hold_logic.h"
#include "drawn_pattern.h"
#include "drawn_pulse_queue.h"

#include <queue>
#include <chrono>
#include <new>
#include "force_limit_logic.h"
#include "nearer_end_logic.h"
#include "streaming_logic.h"
#include "constants/Config.h"
#include "ossm/state/calibration.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/board.h"
#include "services/communication/nimble.h"
#include "services/communication/queue.h"
#include "services/forceLimit.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/tasks.h"

namespace sml = boost::sml;
using namespace sml;

namespace streaming {

static void startStreamingTask(void *pvParameters) {
    const uint64_t safetyRevision = *static_cast<uint64_t *>(pvParameters);
    delete static_cast<uint64_t *>(pvParameters);
    if (!motorSafetyEventCurrent(safetyRevision)) { vTaskDelete(nullptr); return; }
    if (!motorSafetyBeginNormalOperation(safetyRevision)) {
        stateMachine->process_event(MotorSafetyFault{safetyRevision});
        vTaskDelete(nullptr); return;
    }
    // Own the shared stepper config at mode entry (see simple_penetration.cpp:
    // StrokeEngine leaves the shared DIR polarity inverted and the counter in
    // its own frame; this mode's targets are native-frame absolutes).
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!motorSafetyEventCurrent(safetyRevision) || !enableMotorOutputs()) {
        stateMachine->process_event(MotorSafetyFault{safetyRevision});
        vTaskDelete(nullptr);
        return;
    }

    auto isInCorrectState = [safetyRevision]() {
        if (!motorSafetyEventCurrent(safetyRevision)) return false;
        return stateMachine->is("streaming"_s) ||
               stateMachine->is("streaming.preflight"_s) ||
               stateMachine->is("streaming.idle"_s);
    };

    auto best = std::chrono::steady_clock::now();
    PositionTime lastPositionTime{};

    // Reset the queue to clear any existing commands
    targetQueue.clear();

    const uint32_t maxSpeed = Config::Driver::maxSpeedMmPerSecond * (1_mm);
    const uint32_t maxAccel = Config::Driver::maxAcceleration * (1_mm);

    // Set initial max speed and acceleration
    stepper->setSpeedInHz(maxSpeed);
    stepper->setAcceleration(maxAccel);

    setDrawnPatternReady(safetyRevision, true);
    PositionTime targetPositionTime{};
    bool haveTarget = false;
    streaming_logic::ExtensionHold extensionHold;
    bool drawing = false; // a drawn pattern had the last turn
    // A streamed move was started, and nothing has ended it early since. Where
    // it goes, and the deepest point at the last look.
    bool underWay = false;
    int32_t target = 0;
    int32_t lastDeepest = 0;
    // From the speed the carriage has, within Sensation (at least 1 %, for a
    // brake of less than a second), but never softer than the move's own ramp:
    // it always stops before the target it had.
    auto hardestBrake = [&] {
        const uint32_t ramp = stepper->getAcceleration();
        const uint32_t accelLimit = maxAccel * (max(settings.sensation, 1.0f) / 100.0);
        const uint32_t speed = max(stepper->getSpeedInMilliHz(), stepper->runningSpeedInMilliHz()) / 1000;
        return force_limit::brakeAcceleration(
            speed, ramp, force_limit::brakeMs, max(accelLimit, ramp));
    };
    auto endRunningMove = [&] {
        if (!underWay) return;
        underWay = false;
        stepper->setAcceleration(hardestBrake());
        stepper->applySpeedAcceleration();
        stepper->stopMoveForOwner(safetyRevision, motorSafetyEventCurrent);
    };
    // A smaller Depth counts for the move that is on its way out, too: it ends
    // there or, too late for that, as at Speed 0.
    auto endAtDepth = [&](int32_t deepest) {
        if (!underWay || !stepper->isRunning()) return;
        const MotionAxis::Brake brake = stepper->runningBrake();
        const bool out = brake.steps < 0 || target < brake.from;
        if (!out || (target >= deepest && brake.from + brake.steps >= deepest)) return;
        // nearer_end counts outwards, the native frame inwards.
        const auto end = nearer_end::endAt(-deepest, -brake.from, -brake.steps,
                                           stepper->runningAcceleration(), hardestBrake());
        stepper->setAcceleration(end.acceleration);
        // The drive guard can soften the brake: it would end past it, too.
        if (end.pastLimit || stepper->runningAcceleration() < end.acceleration) {
            endRunningMove();
            return;
        }
        target = max(target, deepest);
        stepper->moveToForOwner(target, safetyRevision, motorSafetyEventCurrent, false);
    };
    const char *exitReason = "mode_exit";
    for (;;) {
        const uint32_t wakeUs = patternServiceMicros();
        if (!isInCorrectState()) break;
        if (!calibration.isHomed) {
            exitReason = "reference_lost";
            stateMachine->process_event(PatternReferenceLost{safetyRevision});
            break;
        }
        if (!motorSafetyCanEnableOutputs()) { exitReason = "guard"; break; }
        if (drawing) {
            // Past the force ceiling, or held at the motor's own cap: the
            // drawing's clock runs on while the carriage waits there, and it
            // joins in again when the drawing comes back. This comes before
            // the next row goes out, which then already knows it.
            drawn_hold::Load load;
            load.limited = forceLimit::active();
            load.yield = forceLimit::takeYield();
            load.waits = load.yield && forceLimit::yieldWaits();
            load.carriage = forceLimit::heldCarriage();
            loadDrawnPattern(load);
        }
        bool refillNow;
        uint32_t overUs;
        drawing = serviceDrawnPattern(safetyRevision, wakeUs, &refillNow, &overUs);
        if (drawing) {
            extensionHold.clear();
            haveTarget = false;
            underWay = false;
            lastPositionTime = {};
            best = std::chrono::steady_clock::now();
            // A depleted raw queue gets another separately guarded turn.
            // All other paths, including driver retries, yield a full tick,
            // or up to three while the driver has no room for the next row.
            if (!refillNow) vTaskDelay(pdMS_TO_TICKS(drawn_pattern::feederSleepMs(overUs)));
            continue;
        }
        // Past the force ceiling, or held at the motor's own cap: stop the
        // streamed move here and take no deeper point until the stream asks
        // for a retraction. The carriage then follows the stream again at the
        // speed that is set.
        if (forceLimit::takeYield()) {
            forceLimit::endStroke(safetyRevision, motorSafetyEventCurrent);
            underWay = false;
            extensionHold.yielded();
        } else if (extensionHold.held() && !forceLimit::active()) {
            // The limit was switched off while the carriage waited.
            extensionHold.clear();
        }
        // Speed 0 ends the move that is on its way, and lets the targets pass
        // until there is a speed again. A knob at its stop can read a little
        // more than 0.
        const bool isSpeedZero = settings.speed < Config::Advanced::commandDeadZonePercentage;
        if (isSpeedZero && stepper->isRunning()) endRunningMove();
        const int32_t deepest = streaming_logic::deepestTarget(settings.depth, calibration.measuredStrokeSteps);
        if (deepest > lastDeepest) endAtDepth(deepest);
        lastDeepest = deepest;
        // Keep the actual popped item pending while waiting for reversal.
        // Producers can replace the front of a full queue at any time.
        PositionTime next;
        if (haveTarget && targetQueue.peek(next) && next.now) haveTarget = false;
        if (!haveTarget) haveTarget = targetQueue.pop(targetPositionTime);
        if (!haveTarget) {
            vTaskDelay(1);
            continue;
        }
        const int delta = targetPositionTime.position - lastPositionTime.position;
        targetPositionTime.direction = streaming_logic::waypointDirection(delta, lastPositionTime.direction);
        const bool running = stepper->isRunning();
        if (targetPositionTime.direction != lastPositionTime.direction && running) {
            if (targetPositionTime.now) endRunningMove();
            vTaskDelay(1);
            continue;
        }
        haveTarget = false;

        float timeSeconds = targetPositionTime.inTime / 1000.0f;

        // settime is when the message was received. If we trust the source we can reduce perceived lag by creating a buffer.
        if (USE_LATENCY_COMPENSATION){
            const uint16_t currentBuffer = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - best).count();
            int16_t mincomp =  min(int(settings.buffer * 2),int(lastPositionTime.inTime));
            int16_t offset = mincomp - currentBuffer;
            int16_t lag = std::chrono::duration_cast<std::chrono::milliseconds>(targetPositionTime.setTime - best).count();
            if (lag < 0 || lag > mincomp * 10 || targetPositionTime.now){
                best = targetPositionTime.setTime;
                lag = 0;
                offset = 0;
            }
            best += std::chrono::milliseconds(targetPositionTime.inTime);
            ESP_LOGD("Streaming", "Lagency Compensation - Lag: %d, Buffer: %d/%d", lag, currentBuffer, mincomp);
            if (offset < 0){
                // Shorten time up to 1/4 of the total time.
                offset = max(int16_t(targetPositionTime.inTime/-4), offset);
            }
            timeSeconds += offset/1000.0f;
        } else {
            best = std::chrono::steady_clock::now();
        }
        lastPositionTime = targetPositionTime;
        int32_t maxStroke = streaming_logic::calculateMaxStroke(
            settings.stroke, settings.depth,
            calibration.measuredStrokeSteps);
        int32_t depth = streaming_logic::calculateDepthOffset(
            calibration.measuredStrokeSteps, maxStroke, settings.depth);
        const uint32_t speedLimit = isSpeedZero ? 0 : maxSpeed * (settings.speed / 100.0);
        const uint32_t accelLimit = maxAccel * (settings.sensation / 100.0);
        // Never ask for a point outside the homed travel, whatever the
        // stream sent.
        const int32_t requestedPosition = streaming_logic::clampToHomedTravel(
            streaming_logic::scaleStreamPosition(targetPositionTime.position, maxStroke, depth),
            calibration.measuredStrokeSteps);
        const int32_t currentPosition = stepper->getCurrentPosition();
        // Which way the carriage really goes from where it stands. The first
        // target has none before it, and a move can end short of its target.
        if (!running) {
            lastPositionTime.direction = streaming_logic::waypointDirection(
                requestedPosition - currentPosition, lastPositionTime.direction);
        }
        // The point is consumed either way, so the stream's timing carries on.
        if (!extensionHold.allows(currentPosition, requestedPosition, static_cast<int32_t>(1_mm))) {
            vTaskDelay(1);
            continue;
        }
        auto move = streaming_logic::planMotion(
            currentPosition, requestedPosition, timeSeconds, speedLimit, accelLimit, 1_mm);
        if (move.distance > 0) {
            if (stepper->isRunning()) {
                move.acceleration = max(stepper->getAcceleration(), move.acceleration);
            }
            stepper->setAcceleration(move.acceleration);
            stepper->setSpeedInHz(move.speed);
            stepper->moveToForOwner(move.targetPosition, safetyRevision, motorSafetyEventCurrent, false);
            underWay = true;
            target = move.targetPosition;

            ESP_LOGI("Streaming", "P(%d): %ld -> %ld = %ld, T: %.3f, S: %lu, A: %lu, Q: %zu",
                     targetPositionTime.position, static_cast<long>(currentPosition),
                     static_cast<long>(move.targetPosition), static_cast<long>(move.distance),
                     timeSeconds, static_cast<unsigned long>(move.speed),
                     static_cast<unsigned long>(move.acceleration), targetQueue.size());
        } else if (targetPositionTime.now && running) {
            // It can't move (Speed 0, no time), but the running move is over.
            endRunningMove();
        }
        vTaskDelay(1);
    }

    setDrawnPatternReady(safetyRevision, false, exitReason);
    vTaskDelete(nullptr);
}

void startStreaming() {
    // Keep the current low-stack allocation and retry policy. The captured
    // revision stays fixed while task creation retries, so stop cannot be undone.
    const uint32_t stackSize = 5 * configMINIMAL_STACK_SIZE;
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (!revision) return;
    // Keep radio callbacks off the timed refill core. HAT sampling and the
    // pulse driver can preempt the feeder even during a low-water refill.
    if (!Tasks::startOperation(startStreamingTask, "startStreamingTask",
                               stackSize, nullptr, revision, Tasks::stepperCore,
                               Tasks::streamingPriority)) {
        delete revision;
        return;
    }
}

}  // namespace streaming
