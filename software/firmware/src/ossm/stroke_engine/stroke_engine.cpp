#include "stroke_engine.h"

#include <mqtt_client.h>
#include <atomic>
#include <new>

#include "constants/UserConfig.h"
#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/communication/mqtt.h"
#include "services/forceLimit.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/tasks.h"
#include "stroke_points_logic.h"
#include "structs/SettingPercents.h"
#include "utils/StrokeEngineHelper.h"

namespace sml = boost::sml;
using namespace sml;

namespace stroke_engine {

static void startStatePublisherWhenUseful();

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

    Stroker.setSensation(calculateSensation(settings.sensation), true);

    Stroker.setDepth(0.01f * settings.depth * abs(measuredStrokeMm), true);
    Stroker.setStroke(0.01f * settings.stroke * abs(measuredStrokeMm), true);
    // An app or a remote may have chosen another one before the mode started.
    setEnginePattern(lastSetting.pattern);

    // Once the nearest or the deepest point is set, the travel follows the two
    // settings from here on: a wider one bit by bit, a narrower one at once.
    const auto travelNow = [&strokingMachine](const streaming::PlayWindow &window) {
        return stroke_points::strokeEngineSpan({window.stroke, window.depth}, strokingMachine.physicalTravel,
                                               strokingMachine.keepoutBoundary);
    };
    stroke_points::Glide travel;
    travel.start(travelNow({settings.stroke, settings.depth, false}), millis());
    bool widening = false;
    bool followsPoints = false;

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
        // Pairing or the MQTT connection may arrive during play.
        startStatePublisherWhenUseful();
        if (patternStart.due(isChangeSignificant(lastSetting.speed, settings.speed) ||
                             wasLastSpeedCommandFromBLE())) {
            bool hasTask = true;
            // Speed is float, so give a little wiggle room here to assume 0
            if (settings.speed < 0.1f) {
                Stroker.stopMotionForOwner(safetyRevision);
            } else if (Stroker.getState() == READY) {
                // Its task is there from boot, unless memory was short then.
                hasTask = Stroker.prepare();
                if (hasTask) Stroker.startPatternForOwner(safetyRevision);
            }
            Tasks::modeStart = patternStart.tried(hasTask);

            Stroker.setSpeed(settings.speed, true);
            lastSetting.speed = settings.speed;
        }

        const streaming::PlayWindow window = streaming::playWindow();
        if (window.gradual) {
            const stroke_points::Span wanted = travelNow(window);
            const stroke_points::Span before = travel.at();
            const stroke_points::Span now =
                travel.step(wanted, millis(), stroke_points::growMmPerSecond);
            if (!followsPoints || now.nearest != before.nearest || now.deepest != before.deepest)
                Stroker.setWindow(now.deepest, now.deepest - now.nearest,
                                  0.01f * stroke_points::usualStroke * strokingMachine.physicalTravel,
                                  now.deepest < before.deepest);
            followsPoints = true;
            widening = now.nearest != wanted.nearest || now.deepest != wanted.deepest;
        } else {
            if (lastSetting.stroke != window.stroke) {
                float newStroke = 0.01f * window.stroke * abs(measuredStrokeMm);
                ESP_LOGD("UTILS", "change stroke: %f %f", window.stroke,
                         newStroke);
                Stroker.setStroke(newStroke, true);
                lastSetting.stroke = window.stroke;
            }

            if (lastSetting.depth != window.depth) {
                float newDepth = 0.01f * window.depth * abs(measuredStrokeMm);
                ESP_LOGD("UTILS", "change depth: %f %f", window.depth, newDepth);
                Stroker.setDepth(newDepth, false);
                lastSetting.depth = window.depth;
            }
            travel.start(travelNow(window), millis());
        }

        if (lastSetting.sensation != settings.sensation) {
            float newSensation = calculateSensation(settings.sensation);
            ESP_LOGD("UTILS", "change sensation: %f %f", settings.sensation,
                     newSensation);
            Stroker.setSensation(newSensation, false);
            lastSetting.sensation = settings.sensation;
        }

        if (lastSetting.pattern != settings.pattern) {
            lastSetting.pattern = settings.pattern;
            ESP_LOGD("UTILS", "change pattern: %d", lastSetting.pattern);
            setEnginePattern(lastSetting.pattern);
        }

        if (widening) {
            vTaskDelay(50);
        } else if (bleState.hasActiveConnection || window.gradual) {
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

// One publisher at a time, also when a new play starts while the last
// one's publisher is still asleep (it then carries on).
static std::atomic<bool> statePublisherRunning{false};

static void publishStateTask(void *pvParameters) {
    auto isInCorrectState = []() {
        return stateMachine->is("strokeEngine"_s) ||
               stateMachine->is("strokeEngine.idle"_s) ||
               stateMachine->is("strokeEngine.pattern"_s);
    };

    const TickType_t publishInterval = pdMS_TO_TICKS(
        (int)(1000.0f / UserConfig::mqttPublishFrequencyHz));

    TickType_t lastWakeTime = xTaskGetTickCount();

    while (isInCorrectState()) {
        if (!mqttConnected || !pages::isOssmPaired()) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            lastWakeTime = xTaskGetTickCount();
            continue;
        }

        vTaskDelayUntil(&lastWakeTime, publishInterval);

        String payload = ossm->getCurrentState(/*includePairingCode=*/false);
        String topic = mqttTopic();

        int result = esp_mqtt_client_publish(
            mqttClient, topic.c_str(), payload.c_str(), payload.length(), 0,
            false);

        if (result < 0) {
            ESP_LOGD("MQTT", "Publish failed: %d", result);
            vTaskDelay(pdMS_TO_TICKS(1000));
            lastWakeTime = xTaskGetTickCount();
        }
    }

    statePublisherRunning = false;
    vTaskDelete(nullptr);
}

// The publisher has nothing to do on an OSSM that is not paired to the
// dashboard or has no MQTT connection, which is every Bluetooth-only OSSM.
// Created with every play regardless, its 3.8 KB stack only split the free
// internal RAM. Create it once there is something to publish to.
static void startStatePublisherWhenUseful() {
    static bool failureLogged = false;
    if (!mqttConnected || !pages::isOssmPaired()) return;
    if (statePublisherRunning.exchange(true)) return;
    if (xTaskCreatePinnedToCore(publishStateTask, "publishStateTask",
                                5 * configMINIMAL_STACK_SIZE, nullptr,
                                tskIDLE_PRIORITY + 1, nullptr,
                                Tasks::operationTaskCore) == pdPASS) {
        failureLogged = false;
        return;
    }
    statePublisherRunning = false;
    // Asked again on the control task's next pass: report the first failure.
    if (!failureLogged) {
        failureLogged = true;
        ESP_LOGE("StrokeEngine", "Could not create the state publishing task");
    }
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
        return;
    }

    startStatePublisherWhenUseful();
}

}  // namespace stroke_engine
