#include "simple_penetration.h"
#include <new>

#include "drive_cap_logic.h"
#include "simple_pen_logic.h"
#include "constants/Config.h"
#include "ossm/state/calibration.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/communication/nimble.h"
#include "services/communication/queue.h"
#include "services/forceLimit.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/tasks.h"
#include "stroke_points_logic.h"

namespace sml = boost::sml;
using namespace sml;

namespace simple_penetration {

static void startSimplePenetrationTask(void *pvParameters) {
    const uint64_t safetyRevision = *static_cast<uint64_t *>(pvParameters);
    delete static_cast<uint64_t *>(pvParameters);
    if (!motorSafetyEventCurrent(safetyRevision)) { vTaskDelete(nullptr); return; }
    if (!motorSafetyBeginNormalOperation(safetyRevision)) {
        stateMachine->process_event(MotorSafetyFault{safetyRevision});
        vTaskDelete(nullptr); return;
    }
    // Own the shared stepper config at mode entry: a preceding StrokeEngine
    // session leaves the shared DIR polarity inverted (StrokeEngine::begin)
    // and the counter in the StrokeEngine frame; only homing resets them.
    // This mode's targets are native-frame absolutes with normal polarity,
    // so reconcile both explicitly (exact math, no motion) — otherwise every
    // stroke runs physically reversed and/or displaced into a hard stop.
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!motorSafetyEventCurrent(safetyRevision) || !enableMotorOutputs()) {
        stateMachine->process_event(MotorSafetyFault{safetyRevision});
        vTaskDelete(nullptr);
        return;
    }

    int fullStrokeCount = 0;
    static int32_t targetPosition = 0;

    auto isInCorrectState = [safetyRevision]() {
        if (!motorSafetyEventCurrent(safetyRevision)) return false;
        // Add any states that you want to support here.
        return stateMachine->is("simplePenetration"_s) ||
               stateMachine->is("simplePenetration.idle"_s);
    };

    double lastSpeed = 0;

    bool stopped = false;
    // After the force limit stopped a stroke that is pressing at the motor's
    // own cap: the turn-around waits until the stroke would have been back.
    bool holding = false;
    uint32_t holdFromMs = 0;
    uint32_t holdForMs = 0;

    // How deep the next stroke goes, in percent. Once the deepest point is
    // set, a deeper one comes bit by bit.
    stroke_points::Glide reach;
    const float growPercentPerSecond =
        100 * stroke_points::growMmPerSecond * (1_mm) / std::fabs(calibration.measuredStrokeSteps);

    while (isInCorrectState()) {
        if (!motorSafetyCanEnableOutputs()) break;
        auto speed = simple_pen_logic::calculateSpeed(
            settings.speed, Config::Driver::maxSpeedMmPerSecond, (1_mm));
        auto acceleration = simple_pen_logic::calculateAcceleration(
            settings.speed, Config::Driver::maxSpeedMmPerSecond,
            Config::Advanced::accelerationScaling, (1_mm));

        // Read in this order: a point sets gradualTravel first, then the stroke.
        const stroke_points::Span wanted{0, settings.stroke};
        const uint32_t nowMs = millis();
        reach.pass(wanted, settings.gradualTravel, nowMs, growPercentPerSecond);

        // Use the effective speed after PlayControls has applied either the
        // physical knob or the BLE override. Checking the raw knob here makes
        // a valid BLE speed command unable to start motion when the knob is at
        // zero, even when speedKnobAsLimit is disabled.
        bool isSpeedZero = simple_pen_logic::isInDeadZone(
            settings.speed, Config::Advanced::commandDeadZonePercentage);
        bool isSpeedChanged =
            !isSpeedZero && simple_pen_logic::isSpeedChangeSignificant(
                                lastSpeed, speed,
                                Config::Advanced::commandDeadZonePercentage);
        bool isAtTarget =
            abs(targetPosition - stepper->getCurrentPosition()) == 0;

        // If the speed is zero, then stop the stepper and wait for the next
        if (isSpeedZero) {
            stepper->stopMoveForOwner(safetyRevision, motorSafetyEventCurrent);
            holding = false;
            stopped = true;
            vTaskDelay(100);
            continue;
        }
        if (simple_pen_logic::stopStillRuns(stopped, stepper->isRunning())) {
            vTaskDelay(1);
            continue;
        }

        // If the speed is greater than the dead-zone, and the speed has changed
        // by more than the dead-zone, then update the stepper.
        // This must be done in the same task that the stepper is running in.
        if (isSpeedChanged) {
            lastSpeed = speed;
            stepper->setAcceleration(acceleration);
            stepper->setSpeedInHz(speed);
        }
        // Go on after a stop, with the speed and brake that are set above: the
        // stepper takes both only together with a target.
        if (stopped) {
            stepper->moveToForOwner(targetPosition, safetyRevision, motorSafetyEventCurrent, false);
            stopped = false;
        }

        // Past the force ceiling on the way out: this stroke ends here.
        // Brake, then let the loop turn around as if the stroke had reached
        // its end, and retract at the speed that is set.
        if (forceLimit::takeYield() && !isAtTarget) {
            const bool waits = forceLimit::yieldWaits();
            forceLimit::endStroke(safetyRevision, motorSafetyEventCurrent);
            if (!isInCorrectState()) break;
            const int32_t here = stepper->getCurrentPosition();
            if (waits) {
                holding = true;
                holdFromMs = millis();
                holdForMs = drive_cap::holdMilliseconds(
                    static_cast<float>(targetPosition - here), static_cast<float>(targetPosition),
                    static_cast<float>(speed), static_cast<float>(acceleration));
            }
            targetPosition = here;
            lastSpeed = 0;
            continue;
        }
        if (holding) {
            if (millis() - holdFromMs < holdForMs) {
                vTaskDelay(1);
                continue;
            }
            holding = false;
        }

        // If the stepper is not at the target, then wait for the next loop
        if (!isAtTarget) {
            vTaskDelay(1);
            // more than zero
            continue;
        }

        bool nextDirection = !calibration.isForward;
        calibration.isForward = nextDirection;

        targetPosition = simple_pen_logic::calculateTarget(
            calibration.isForward, reach.at().deepest,
            calibration.measuredStrokeSteps);

        ESP_LOGV("SimplePenetration", "target: %f,\tspeed: %f,\tacc: %f",
                 targetPosition, speed, acceleration);

        stepper->moveToForOwner(targetPosition, safetyRevision, motorSafetyEventCurrent, false);

        if (settings.speed > Config::Advanced::commandDeadZonePercentage &&
            settings.stroke >
                (long)Config::Advanced::commandDeadZonePercentage) {
            fullStrokeCount++;
            session.strokeCount = floor(fullStrokeCount / 2);

            // This calculation assumes that at the end of every stroke you have
            // a whole positive distance, equal to maximum target position.
            session.distanceMeters +=
                (((float)settings.stroke / 100.0) *
                 calibration.measuredStrokeSteps / (1_mm)) /
                1000.0;
        }

        vTaskDelay(1);
    }

    vTaskDelete(nullptr);
}

void startSimplePenetration() {
    // Keep the current low-stack allocation and retry policy. The captured
    // revision stays fixed while task creation retries, so stop cannot be undone.
    // 2,048 B: the task used 804 of 3,072 B (Test Rig, 2026-12-12).
    const uint32_t stackSize = 2048;
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (!revision) return;
    if (!Tasks::startOperation(startSimplePenetrationTask, "startSimplePenetrationTask",
                               stackSize, &Tasks::runSimplePenetrationTaskH, revision)) {
        delete revision;
        return;
    }
}

}  // namespace simple_penetration
