#include "stroke_engine.h"

#include <new>

#include "ossm/OSSM.h"
#include "ossm/session_reporter.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/forceLimit.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/tasks.h"
#include "structs/SettingPercents.h"
#include "utils/StrokeEngineHelper.h"

namespace sml = boost::sml;
using namespace sml;

namespace stroke_engine {

static void setEnginePattern(StrokePatterns pattern) {
    switch (pattern) {
        case StrokePatterns::SimpleStroke:
            Stroker.setPattern(new SimpleStroke("Simple Stroke"), false);
            break;
        case StrokePatterns::TeasingPounding:
            Stroker.setPattern(new TeasingPounding("Teasing Pounding"), false);
            break;
        case StrokePatterns::RoboStroke:
            Stroker.setPattern(new RoboStroke("Robo Stroke"), false);
            break;
        case StrokePatterns::HalfnHalf:
            Stroker.setPattern(new HalfnHalf("Half'n'Half"), false);
            break;
        case StrokePatterns::Deeper:
            Stroker.setPattern(new Deeper("Deeper"), false);
            break;
        case StrokePatterns::StopNGo:
            Stroker.setPattern(new StopNGo("Stop'n'Go"), false);
            break;
        case StrokePatterns::Insist:
            Stroker.setPattern(new Insist("Insist"), false);
            break;
        default:
            break;
    }
}

static void startStrokeEngineTask(void *pvParameters) {
    const uint64_t safetyRevision = *static_cast<uint64_t *>(pvParameters);
    delete static_cast<uint64_t *>(pvParameters);
    if (!motorSafetyEventCurrent(safetyRevision)) { vTaskDelete(nullptr); return; }
    if (!motorSafetyBeginNormalOperation(safetyRevision)) {
        stateMachine->process_event(MotorSafetyFault{safetyRevision});
        vTaskDelete(nullptr);
        return;
    }
    if (!Stroker.bindMotionOwner(safetyRevision, motorSafetyEventCurrent)) {
        vTaskDelete(nullptr);
        return;
    }
    float measuredStrokeMm = calibration.measuredStrokeSteps / (1_mm);

    machineGeometry strokingMachine = {
        .physicalTravel = abs(calibration.measuredStrokeSteps / (1_mm)),
        .keepoutBoundary = 6.0};
    SettingPercents lastSetting = settings;

    // Adopt the StrokeEngine origin only when entering right after a real
    // physical home (justHomed) AND the carriage is actually at the homed rest
    // position (counter ~0). On a go:menu re-entry neither holds, so we
    // preserve the existing counter and skip the re-base that used to
    // accumulate ~6 mm of drift per entry.
    constexpr int32_t HOME_TOL = 40;  // steps (~2 mm at 20 steps/mm)
    bool atHome = calibration.justHomed &&
                  (abs(stepper->getCurrentPosition()) < HOME_TOL);
    calibration.justHomed = false;

    if (atHome) {
        // thisIsHome() below (re-)defines the origin at -keepout: the counter
        // is being re-established, not translated.
        stepperFrame = StepperFrame::StrokeEngine;
    } else {
        // Cross-mode entry (e.g. home -> SimplePenetration -> go:menu ->
        // here): the counter is still a native-frame value; translate it into
        // the StrokeEngine frame exactly (no motion). Same-mode re-entry is a
        // no-op (frame already StrokeEngine) and keeps the counter as-is.
        stepperTranslateFrame(StepperFrame::StrokeEngine);
    }

    Stroker.setStrokeYield(forceLimit::takeYield, forceLimit::yieldWaits, forceLimit::heldCarriage);
    Stroker.begin(&strokingMachine, &servoMotor, stepper);
    Stroker.thisIsHome(5.0f, atHome);

    Stroker.setSensation(calculateSensation(lastSetting.sensation), true);

    Stroker.setDepth(0.01f * lastSetting.depth * abs(measuredStrokeMm), true);
    Stroker.setStroke(0.01f * lastSetting.stroke * abs(measuredStrokeMm), true);
    // An app or a remote may have chosen another one before the mode started.
    setEnginePattern(lastSetting.pattern);

    auto isInCorrectState = [safetyRevision]() {
        if (!motorSafetyEventCurrent(safetyRevision)) return false;
        // Add any states that you want to support here.
        return stateMachine->is("strokeEngine"_s) ||
               stateMachine->is("strokeEngine.idle"_s) ||
               stateMachine->is("strokeEngine.pattern"_s);
    };

    mode_start::PatternStart patternStart;
    while (isInCorrectState()) {
        if (!motorSafetyCanEnableOutputs()) break;
        // Pairing may arrive during play.
        session_reporter::count(safetyRevision);
        // Each setting is read once per pass: the engine takes it when the
        // strokes let go of its lock, and the setting may have gone on by then.
        const float speed = settings.speed;
        if (patternStart.due(isChangeSignificant(lastSetting.speed, speed) ||
                             wasLastSpeedCommandFromBLE())) {
            bool hasTask = true;
            // Speed is float, so give a little wiggle room here to assume 0
            if (speed < 0.1f) {
                Stroker.stopMotionForOwner(safetyRevision);
            } else if (Stroker.getState() == READY) {
                // Its task is there from boot, unless memory was short then.
                hasTask = Stroker.prepare();
                if (hasTask) Stroker.startPatternForOwner(safetyRevision);
            }
            Tasks::modeStart = patternStart.tried(hasTask);

            Stroker.setSpeed(speed, true);
            lastSetting.speed = speed;
        }

        const float stroke = settings.stroke;
        if (lastSetting.stroke != stroke) {
            float newStroke = 0.01f * stroke * abs(measuredStrokeMm);
            ESP_LOGD("UTILS", "change stroke: %f %f", stroke, newStroke);
            Stroker.setStroke(newStroke, true);
            lastSetting.stroke = stroke;
        }

        const float depth = settings.depth;
        if (lastSetting.depth != depth) {
            float newDepth = 0.01f * depth * abs(measuredStrokeMm);
            ESP_LOGD("UTILS", "change depth: %f %f", depth, newDepth);
            Stroker.setDepth(newDepth, false);
            lastSetting.depth = depth;
        }

        const float sensation = settings.sensation;
        if (lastSetting.sensation != sensation) {
            float newSensation = calculateSensation(sensation);
            ESP_LOGD("UTILS", "change sensation: %f %f", sensation, newSensation);
            Stroker.setSensation(newSensation, false);
            lastSetting.sensation = sensation;
        }

        if (lastSetting.pattern != settings.pattern) {
            lastSetting.pattern = settings.pattern;
            ESP_LOGD("UTILS", "change pattern: %d", lastSetting.pattern);
            setEnginePattern(lastSetting.pattern);
        }

        if (bleState.hasActiveConnection) {
            // When connected to BLE, update more frequently for improved
            // responsiveness
            vTaskDelay(100);
        } else {
            vTaskDelay(400);
        }
    }

    Stroker.stopMotionForOwner(safetyRevision);

    vTaskDelete(nullptr);
}

void startStrokeEngine() {
    // Keep the current low-stack allocation and retry policy. The captured
    // revision stays fixed while task creation retries, so stop cannot be undone.
    // 2,048 B: the task used 884 of 3,072 B (Test Rig, 2026-12-12).
    const uint32_t stackSize = 2048;
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (!revision) return;
    if (!Tasks::startOperation(startStrokeEngineTask, "startStrokeEngineTask",
                               stackSize, &Tasks::runStrokeEngineTaskH, revision)) {
        delete revision;
    }
}

}  // namespace stroke_engine
