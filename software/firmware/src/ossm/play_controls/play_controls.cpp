#include "play_controls.h"
#include "ossm/streaming/drawn_pattern.h"
#include "ossm/streaming/saved_pattern.h"

#include <atomic>
#include <cmath>
#include <mutex>
#include <nvs.h>
#include <optional>

#include "Strings.h"
#include "constants/Config.h"
#include "constants/Menu.h"
#include "constants/Pins.h"
#include "services/board.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/pages/health.h"
#include "services/display.h"
#include "services/driveGuard.h"
#include "services/displayStats.h"
#include "services/screenPacer.h"
#include "guard_logic.h"
#include "knob_filter.h"
#include "services/encoder.h"
#include "services/knobLimit.h"
#include "services/forceLimit.h"
#include "force_limit_logic.h"
#include "services/pageTask.h"
#include "services/tasks.h"
#include "structs/SettingPercents.h"
#include "ui.h"
#include "utils/analog.h"
#include "utils/format.h"
#include "components/HeaderBar.h"

namespace sml = boost::sml;
using namespace sml;

namespace play_controls {

static ui::PlayControl toUiPlayControl(PlayControls pc) {
    switch (pc) {
        case PlayControls::STROKE:    return ui::PlayControl::STROKE;
        case PlayControls::SENSATION: return ui::PlayControl::SENSATION;
        case PlayControls::DEPTH:     return ui::PlayControl::DEPTH;
        case PlayControls::BUFFER:    return ui::PlayControl::BUFFER;
        case PlayControls::FORCE:     return ui::PlayControl::FORCE;
    }
    return ui::PlayControl::STROKE;
}

static float &controlSetting(PlayControls pc) {
    switch (pc) {
        case PlayControls::STROKE:    return settings.stroke;
        case PlayControls::SENSATION: return settings.sensation;
        case PlayControls::DEPTH:     return settings.depth;
        case PlayControls::BUFFER:    return settings.buffer;
        case PlayControls::FORCE:     return settings.force;
    }
    return settings.stroke;
}

// The BLE task updates the selected setting immediately. Only its screen task
// repositions the physical encoder, so a remote depth write cannot select a
// pattern or a menu item when a different screen owns the knob.
static std::mutex remoteControlMutex;
static uint32_t remoteControlRevision = 0;

static bool isWindowControl(PlayControls control) {
    return control == PlayControls::STROKE || control == PlayControls::DEPTH;
}

static void setWindow(streaming::DrawnWindowEdit &edit, PlayControls control, float value) {
    edit.set(control == PlayControls::STROKE ? value : settings.stroke,
             control == PlayControls::DEPTH ? value : settings.depth);
}

// How the running mode makes its travel out of Depth and Stroke.
static stroke_points::Mode travelMode() {
    if (stateMachine == nullptr) return stroke_points::Mode::None;
    if (stateMachine->is("strokeEngine.idle"_s) || stateMachine->is("strokeEngine.pattern"_s))
        return stroke_points::Mode::StrokeEngine;
    if (stateMachine->is("streaming.idle"_s)) return stroke_points::Mode::Streaming;
    if (stateMachine->is("simplePenetration.idle"_s)) return stroke_points::Mode::SimplePenetration;
    return stroke_points::Mode::None;
}

static float travelReach() {
    return stroke_points::strokeEngineReach(
        std::fabs(calibration.measuredStrokeSteps / Config::Driver::stepsPerMM), Config::Advanced::strokeZeroOffsetMm);
}

static stroke_points::Points pointsNow(stroke_points::Mode mode) {
    return stroke_points::pointsOf(mode, {settings.stroke, settings.depth}, travelReach());
}

static bool placePoint(streaming::DrawnWindowEdit &edit, stroke_points::Mode mode, stroke_points::Point point,
                       float value) {
    stroke_points::Travel travel{settings.stroke, settings.depth};
    if (!stroke_points::place(mode, point, value, travelReach(), travel)) return false;
    edit.set(travel.stroke, travel.depth, true);
    return true;
}

// Depth's page is the one for the deepest point, Stroke's for the nearest.
static stroke_points::Point pointOf(PlayControls control) {
    return control == PlayControls::STROKE ? stroke_points::Point::Nearest : stroke_points::Point::Deepest;
}

bool readPoint(stroke_points::Point point, float &value) {
    const stroke_points::Mode mode = travelMode();
    if (!stroke_points::has(mode, point)) return false;
    const stroke_points::Points now = pointsNow(mode);
    value = point == stroke_points::Point::Nearest ? now.nearest : now.deepest;
    return true;
}

bool setRemotePoint(stroke_points::Point point, float value) {
    streaming::DrawnWindowEdit edit;
    std::lock_guard<std::mutex> lock(remoteControlMutex);
    const stroke_points::Mode mode = travelMode();
    if (!placePoint(edit, mode, point, value)) return false;
    session.playControl = mode != stroke_points::Mode::SimplePenetration && point == stroke_points::Point::Deepest
                              ? PlayControls::DEPTH
                              : PlayControls::STROKE;
    ++remoteControlRevision;
    return true;
}

static constexpr const char *knobStorage = "playKnob";
static constexpr const char *knobStorageKey = "points";
static std::atomic<bool> knobPoints{false};

void loadKnobChoice() {
    nvs_handle_t handle;
    if (nvs_open(knobStorage, NVS_READONLY, &handle) != ESP_OK) return;
    uint8_t stored = 0;
    knobPoints = nvs_get_u8(handle, knobStorageKey, &stored) == ESP_OK && stored == 1;
    nvs_close(handle);
}

bool knobSetsPoints() { return knobPoints.load(); }

void togglePointsKnob() {
    const bool points = !knobPoints.load();
    knobPoints = points;
    nvs_handle_t handle;
    bool stored = false;
    if (nvs_open(knobStorage, NVS_READWRITE, &handle) == ESP_OK) {
        stored = nvs_set_u8(handle, knobStorageKey, points ? 1 : 0) == ESP_OK && nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
    }
    if (!stored) ESP_LOGW("PlayControls", "The knob's choice could not be stored");
}

// Simple Penetration has one control, and its Stroke is its deepest point.
static bool showsPoints(stroke_points::Mode mode) {
    return stroke_points::has(mode, stroke_points::Point::Nearest) && knobSetsPoints();
}

static float knobValue(PlayControls control, stroke_points::Mode mode) {
    if (!isWindowControl(control) || !showsPoints(mode)) return stroke_points::knobPercent(controlSetting(control));
    const stroke_points::Points now = pointsNow(mode);
    return stroke_points::knobPercent(control == PlayControls::STROKE ? now.nearest : now.deepest);
}

float knobValue(PlayControls control) { return knobValue(control, travelMode()); }

void setRemoteControl(PlayControls control, float value) {
    std::optional<streaming::DrawnWindowEdit> edit;
    if (isWindowControl(control)) edit.emplace();
    std::lock_guard<std::mutex> lock(remoteControlMutex);
    session.playControl = control;
    if (edit) setWindow(*edit, control, value);
    else controlSetting(control) = value;
    ++remoteControlRevision;
}

void setRemoteForce(float value) {
    // Unlike the other settings this never moves the knob onto Force: only
    // Stroke Engine's screen can show it and click away from it again.
    std::lock_guard<std::mutex> lock(remoteControlMutex);
    settings.force = force_limit::clampPercent(value);
    ++remoteControlRevision;
}

// Everything a setting bar draws from its value: the fill height and the
// three quarter marks. Two values with the same key draw the same bar.
static int barKey(float value) {
    const float percent = value < 0 ? 0 : value > 100 ? 100 : value;
    return static_cast<int>(ceilf(percent / 2)) * 8 + (percent >= 75 ? 4 : 0) +
           (percent >= 50 ? 2 : 0) + (percent >= 25 ? 1 : 0);
}

// What the play screen last drew. The loop runs every 8 ms and redraws only
// when one of these would look different.
struct ShownPlay {
    int speed = -1, stroke = -1, depth = -1, sensation = -1, buffer = -1;
    int force = -1, control = -1, strokeCount = -1;
    bool showForce = false;
    const char *header = nullptr;
    uint32_t headerHash = 0;  // the drive guard's header changes in place
    uint32_t seconds = UINT32_MAX;

    bool operator==(const ShownPlay &other) const {
        return speed == other.speed && stroke == other.stroke && depth == other.depth &&
               sensation == other.sensation && buffer == other.buffer &&
               force == other.force && control == other.control &&
               strokeCount == other.strokeCount && showForce == other.showForce &&
               header == other.header && headerHash == other.headerHash && seconds == other.seconds;
    }
};

static void drawPlayControlsTask(void *pvParameters) {
    const uint32_t screen = static_cast<PageTask *>(pvParameters)->screen();
    const TaskHandle_t screenTask = xTaskGetCurrentTaskHandle();
    auto isInCorrectState = [screenTask]() {
        if (screenTask != Tasks::drawPlayControlsTaskH) return false;
        return stateMachine->is("simplePenetration"_s) ||
               stateMachine->is("simplePenetration.idle"_s) ||
               stateMachine->is("strokeEngine"_s) ||
               stateMachine->is("strokeEngine.idle"_s) ||
               stateMachine->is("streaming"_s) ||
               stateMachine->is("streaming.idle"_s);
    };

    if (!isInCorrectState()) {
        vTaskDelete(nullptr);
        return;
    }

    encoder.setAcceleration(10);
    encoder.setBoundaries(0, 100, false);
    uint32_t lastRemoteControl;
    {
        std::lock_guard<std::mutex> lock(remoteControlMutex);
        encoder.setEncoderValue(knobValue(session.playControl));
        lastRemoteControl = remoteControlRevision;
    }

    SettingPercents next = {0, 0, 0, 0, 0};
    // What the knob and BLE ask for. Reaching the force ceiling never lowers
    // it; only missing HAT readings (with a ceiling set) hold the speed at 0.
    float requestedSpeed = settings.speed;
    char forceHeader[24];
    char guardHeader[24] = {};
    uint32_t guardAskedAt = 0, guardSpokeAt = 0;

    bool isStrokeEngine = stateMachine->is("strokeEngine"_s) ||
                          stateMachine->is("strokeEngine.idle"_s);

    bool isStreaming = stateMachine->is("streaming"_s) ||
                       stateMachine->is("streaming.idle"_s);

    uint32_t lastClick = encoderClick.snapshot();

    showHeaderIcons = true;
    vTaskDelay(100);

    PageSpeed pageSpeed(screen);
    knob_filter::TurnDetector knobTurn;
    knobTurn.reset(settings.speedKnob, millis());
    ShownPlay shown;
    static String distStr;
    static String timeStr;
    uint32_t distanceCheckedAt = 0;
    bool distanceChanged = true;
    // The load trace under the Speed label (Stroke Engine with an OSSM HAT).
    static force_limit::Chart forceChart;
    forceChart.reset();
    forceLimit::takePeakPercent();
    bool chartChanged = false;
    bool chartShown = false;
    ScreenPacer pacer;

    while (isInCorrectState()) {
        displayStats::loop();
        const uint32_t click = encoderClick.snapshot();

#ifdef AJ_DEVELOPMENT_HARDWARE
        next.speedKnob = 0;
#else
        next.speedKnob = pollSpeedKnobPercent();
#endif
        // Turning the knob down takes the speed back from Bluetooth, if it
        // asks for less than Bluetooth does.
        if (knobTurn.turned(next.speedKnob, millis()) &&
            next.speedKnob < requestedSpeed &&
            next.speedKnob < settings.speedBLE.value_or(100)) {
            ::resetLastSpeedCommandWasFromBLE();
        }

        // A Bluetooth controller that left holds the speed at zero. With the
        // knob at zero too, the knob sets the speed again.
        if (guard_logic::knobTakesSpeedBack(::hasActiveBLE(), settings.speedBLE.has_value(),
                                            settings.speedBLE.value_or(0), next.speedKnob,
                                            Config::Advanced::commandDeadZonePercentage)) {
            settings.speedBLE = std::nullopt;
            ::resetLastSpeedCommandWasFromBLE();
        }

        next.speed = knobLimit::speed(next.speedKnob);
        requestedSpeed = next.speed;
        next.speed = pageSpeed.use(next.speed, next.speedKnob);
        // 1, or 0 while a force ceiling is set and cannot be measured.
        next.speed *= forceLimit::speedScale();

        if (next.speed != settings.speed) settings.speed = next.speed;

        settings.speedKnob = next.speedKnob;

        // A click can turn the knob and transfer the encoder to another screen
        // while the speed-pot read is in progress. Restore the current setting
        // after a click, and commit the sample only while its control owns it.
        PlayControls loopControl;
        std::optional<float> windowValue;
        const stroke_points::Mode mode = travelMode();
        const bool showPoints = showsPoints(mode);
        {
            std::lock_guard<std::mutex> lock(remoteControlMutex);
            loopControl = session.playControl;
            if (encoderClick.unchangedAndIdle(click) && isInCorrectState()) {
                const float value = knobValue(loopControl, mode);
                if (lastClick != click || lastRemoteControl != remoteControlRevision) {
                    encoder.setEncoderValue(value);
                    lastClick = click;
                    lastRemoteControl = remoteControlRevision;
                }
                const auto encoderValue = encoder.readEncoder();
                if (encoderClick.unchangedAndIdle(click) && isInCorrectState() &&
                    session.playControl == loopControl) {
                    if (isWindowControl(loopControl)) {
                        if (value != encoderValue) windowValue = encoderValue;  // the person turned the knob
                    } else {
                        controlSetting(loopControl) = encoderValue;
                    }
                }
            }
        }
        if (windowValue) {
            // A BLE write or click may win while acquiring the mailbox.
            // Revalidate the sample under the knob lock in that same order.
            streaming::DrawnWindowEdit edit;
            std::lock_guard<std::mutex> lock(remoteControlMutex);
            if (remoteControlRevision == lastRemoteControl && session.playControl == loopControl &&
                encoderClick.unchangedAndIdle(click) && isInCorrectState()) {
                if (!showPoints) {
                    setWindow(edit, loopControl, *windowValue);
                } else if (placePoint(edit, mode, pointOf(loopControl), *windowValue) &&
                           knobValue(loopControl, mode) != *windowValue) {
                    // At the other point the knob stops, like at 0 and 100.
                    encoder.setEncoderValue(knobValue(loopControl, mode));
                }
            }
        }

        // The drive guard (services/driveGuard.h) ends play on a servo alarm
        // or a motor too hot to go on.
        if (pages::endPlayForDriveGuard()) {
            pacer.wait();
            continue;
        }

        const uint32_t now = millis();
        const bool showForce = isStrokeEngine && forceLimit::available() &&
            (session.warmUp || loopControl == PlayControls::FORCE ||
             force_limit::enabled(settings.force));
        const char *headerText;
        if (showForce && loopControl == PlayControls::FORCE) {
            headerText = forceHeader;
        } else if (isStrokeEngine) {
            headerText = ui::strings::strokeEngineNames[(int)settings.pattern];
        } else if (isStreaming) {
            headerText = ui::strings::streaming;
            if (streaming::drawnPatternActive())
                headerText = "Pattern: 2x stop";
            else if (streaming::hasSavedPattern())
                headerText = "Saved: 2x play";
        } else {
            headerText = ui::strings::simplePenetration;
        }
        // The controller goes on showing the speed it asked for: say why the
        // machine stays below it. The Force page keeps its own header.
        if (headerText != forceHeader && knobLimit::holdsControllerBack())
            headerText = ui::strings::knobLimitsSpeed;
        // While the drive guard has something to say (hot, slowed, soft
        // braking, low supply), it takes turns with the mode's own header,
        // which says how to stop a drawing. Not on the Force page, whose
        // header is the setting. Ten times a second is enough.
        if (now - guardAskedAt >= 100) {
            guardAskedAt = now;
            if (guardHeader[0] == '\0') guardSpokeAt = now;
            driveGuard::headerText(guardHeader, sizeof(guardHeader));
        }
        uint32_t headerHash = 0;
        if (guardHeader[0] != '\0' && headerText != forceHeader && drive_guard::guardHasHeader(now - guardSpokeAt)) {
            headerText = guardHeader;
            for (const char *c = guardHeader; *c; ++c) headerHash = headerHash * 31 + static_cast<uint8_t>(*c);
        }

        ShownPlay wanted;
        wanted.speed = barKey(next.speed);
        const stroke_points::Points points = showPoints ? pointsNow(mode) : stroke_points::Points{};
        if (showPoints) {
            // This page spells the value out, so every percent counts.
            wanted.stroke = 1000 + static_cast<int>(std::lround(points.nearest));
            wanted.depth = 1000 + static_cast<int>(std::lround(points.deepest));
        } else {
            wanted.stroke = barKey(settings.stroke);
            wanted.depth = barKey(settings.depth);
        }
        wanted.sensation = barKey(settings.sensation);
        wanted.buffer = barKey(settings.buffer);
        // The Force header also spells the value out.
        wanted.force = barKey(settings.force) * 128 + force_limit::clampPercent(settings.force);
        wanted.control = static_cast<int>(loopControl);
        wanted.strokeCount = session.strokeCount;
        wanted.showForce = showForce;
        wanted.header = headerText;
        wanted.headerHash = headerHash;
        wanted.seconds = isStreaming ? 0 : (now - session.startTime) / 1000;

        // Why it does not move yet, over any other header.
        if (pageSpeed.hint()) wanted.header = headerText = pageSpeed.hint();
        const auto modeStart = Tasks::modeStart.load();
        if (modeStart != mode_start::State::Ready)
            wanted.header = headerText = modeStart == mode_start::State::Waiting
                                             ? ui::strings::modeWaiting
                                             : ui::strings::modeGaveUp;

        // The distance travelled changes all the time in Simple Penetration:
        // format it ten times a second and redraw when the text changes.
        if (!isStrokeEngine && !isStreaming && now - distanceCheckedAt >= 100) {
            distanceCheckedAt = now;
            String distance = formatDistance(session.distanceMeters);
            if (distance != distStr) {
                distStr = distance;
                distanceChanged = true;
            }
        }

        // One chart column every 33 ms, each the highest reading since the
        // last: the trace moves 30 times a second while the motor works.
        const bool showChart = isStrokeEngine && forceLimit::available();
        if (showChart) chartChanged |= forceChart.add(forceLimit::takePeakPercent(), now);
        chartChanged |= showChart != chartShown;

        if (wanted == shown && !distanceChanged && !chartChanged) {
            pacer.wait();
            continue;
        }

        if (xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            // A page that replaced this one owns the picture now.
            if (ownsScreen(screen)) {
                if (headerText == forceHeader) {
                    if (force_limit::enabled(settings.force))
                        snprintf(forceHeader, sizeof(forceHeader), "Force limit: %d%%",
                                 force_limit::clampPercent(settings.force));
                    else snprintf(forceHeader, sizeof(forceHeader), "Force limit: off");
                }
                if (!isStreaming && wanted.seconds != shown.seconds) {
                    timeStr = formatTime(now - session.startTime);
                }

                ui::PlayControlsData data{};
                data.speed = next.speed;
                data.stroke = settings.stroke;
                data.sensation = settings.sensation;
                data.depth = settings.depth;
                data.buffer = settings.buffer;
                data.showPoints = showPoints;
                data.nearest = points.nearest;
                data.deepest = points.deepest;
                data.showForce = showForce;
                data.force = settings.force;
                data.activeControl = toUiPlayControl(loopControl);
                data.strokeCount = session.strokeCount;
                data.distanceMeters = session.distanceMeters;
                data.elapsedMs = now - session.startTime;
                data.pattern = (int)settings.pattern;
                data.isStrokeEngine = isStrokeEngine;
                data.isStreaming = isStreaming;
                data.headerText = headerText;
                data.speedLabel = ui::strings::speed;
                data.strokeLabel = ui::strings::stroke;
                data.distanceStr =
                    (!isStrokeEngine && !isStreaming) ? distStr.c_str() : nullptr;
                data.timeStr = !isStreaming ? timeStr.c_str() : nullptr;
                if (showChart) {
                    data.forceTrace = forceChart.values();
                    data.forceTraceCount = forceChart.count();
                }

                ui::drawPlayControls(display.getU8g2(), data);
                flushDisplay();
                shown = wanted;
                distanceChanged = false;
                chartChanged = false;
                chartShown = showChart;
            }
            xSemaphoreGive(displayMutex);
        }

        pacer.wait();
    }

    vTaskDelete(nullptr);
};

// 3,072 B: the page used 1,820 of 2,304 B (Test Rig, 2026-12-12).
// Core 1: the radio and the 5 ms safety checks fill core 0 in play, and a task
// without a core stays wherever it first uses the FPU. Everything that moves
// the motor runs at a higher priority.
static PageTask page(drawPlayControlsTask, "drawPlayControlsTask", 4 * configMINIMAL_STACK_SIZE,
                     &Tasks::drawPlayControlsTaskH, 1);

void drawPlayControls() { page.open(); }

void askForPageAgain() { page.askAgain(); }

}  // namespace play_controls
