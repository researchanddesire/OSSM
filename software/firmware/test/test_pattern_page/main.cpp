// The speed on Stroke Engine's two pages (rad-app#3926).
//
// The real tasks of both run here (play_controls.cpp and pattern_controls.cpp).
// A script turns the knob and sends what an app sends, once per pass of the
// page's loop. The knob's limit is the real one as well (services/knobLimit.cpp):
// a knob that is turned down holds an app back, so its position counts as a
// share of the speed the app asks for.

#include <Arduino.h>
#include <ArduinoFake.h>
#undef abs
#undef round
#undef min
#undef max
#include <unity.h>

#include <atomic>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <freertos/FreeRTOS.h>

#include "encoder_click.h"
#include "mode_start.h"
#include "ossm/state/settings.h"
#include "ui.h"

// ------------------------------------------ what the pages ask of the firmware

#define ESP_LOGW(...) ((void)0)

// utils/StrokeEngineHelper.h
#define STROKE_ENGINE_HELPER_H
enum PlayControls { STROKE, DEPTH, SENSATION, BUFFER, FORCE };

// services/board.h
#define OSSM_SOFTWARE_BOARD_H
bool USE_SPEED_KNOB_AS_LIMIT = true;
float knob = 0;
float pollSpeedKnobPercent() { return knob; }

// ossm/state/state.h: only which page is open.
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
struct {
    std::string open;
    template <class Name>
    bool is(const boost::sml::front::state<Name> &) { return open == Name::c_str(); }
} states, *stateMachine = &states;

// services/display.h: always busy, so nothing is drawn.
#define OSSM_SOFTWARE_DISPLAY_H
struct {
    u8g2_t *getU8g2() { return nullptr; }
} display;
SemaphoreHandle_t displayMutex = nullptr;
void flushDisplay() {}
uint32_t claimScreen() { return 1; }
bool ownsScreen(uint32_t) { return true; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdFALSE; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }

// components/HeaderBar.h
#define OSSM_HEADERBAR_H
bool showHeaderIcons = false;

// services/encoder.h: nobody turns the encoder or clicks.
#define OSSM_SOFTWARE_ENCODER_H
struct {
    long value = 0;
    void setAcceleration(unsigned long) {}
    void setBoundaries(long, long, bool) {}
    void setEncoderValue(long next) { value = next; }
    long readEncoder() { return value; }
} encoder;
EncoderClick encoderClick;

// services/tasks.h
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
TaskHandle_t drawPlayControlsTaskH = nullptr;
TaskHandle_t drawPatternControlsTaskH = nullptr;
std::atomic<mode_start::State> modeStart{mode_start::State::Ready};
}  // namespace Tasks

#define OSSM_SOFTWARE_ANALOG_H

#include "constants/UserConfig.h"
namespace UserConfig {
bool displayMetric = true;
}

#include "services/forceLimit.h"
namespace forceLimit {
bool available() { return false; }
float speedScale() { return 1; }
int takePeakPercent() { return 0; }
}  // namespace forceLimit

// services/driveGuard.h: nothing to say, and no reason to end play.
#include "services/driveGuard.h"
namespace driveGuard {
void headerText(char *out, unsigned) { out[0] = '\0'; }
}  // namespace driveGuard
#include "ossm/pages/health.h"
namespace pages {
bool endPlayForDriveGuard() { return false; }
}  // namespace pages

#include "ossm/streaming/drawn_pattern.h"
#include "ossm/streaming/saved_pattern.h"
namespace streaming {
DrawnWindowEdit::DrawnWindowEdit() {}
DrawnWindowEdit::~DrawnWindowEdit() {}
void DrawnWindowEdit::set(float stroke, float depth, bool gradual) {
    settings.gradualTravel = gradual;
    settings.stroke = stroke;
    settings.depth = depth;
}
bool drawnPatternActive() { return false; }
bool hasSavedPattern() { return false; }
}  // namespace streaming

#include "ossm/state/calibration.h"
CalibrationState calibration{};

// services/panelBus.h: the wired remote's screen answers four times a second.
#include "services/panelBus.h"
uint32_t nowMs = 0;
namespace panelBus {
uint32_t answers() { return nowMs / 250; }
bool missing() { return false; }
}  // namespace panelBus

struct {
    void printf(const char *, ...) {}
} noConsole;
#define Serial noConsole
#include "../../src/services/knobLimit.cpp"
#undef Serial

#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/pattern_controls/pattern_controls.cpp"
#include "../../src/ossm/play_controls/play_controls.cpp"
#include "../../src/services/pageTask.cpp"

// ------------------------------------------------------------------ the clock

namespace {
std::function<void()> afterLook;
int pageTask;
}  // namespace

TickType_t xTaskGetTickCount() { return nowMs; }
void vTaskDelay(TickType_t ticks) { nowMs += ticks; }
// Only the pages' pacer waits this way: once after every look at the knob.
void vTaskDelayUntil(TickType_t *wake, TickType_t period) {
    nowMs = *wake += period;
    afterLook();
}
void vTaskDelete(TaskHandle_t) {}
TaskHandle_t xTaskGetCurrentTaskHandle() { return &pageTask; }
// The page runs until the script closes it.
BaseType_t xTaskCreate(TaskFunction_t run, const char *, uint32_t, void *context, UBaseType_t,
                       TaskHandle_t *handle) {
    *handle = &pageTask;
    run(context);
    return pdTRUE;
}
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *name, uint32_t stackBytes, void *context,
                                   UBaseType_t priority, TaskHandle_t *handle, BaseType_t) {
    return xTaskCreate(run, name, stackBytes, context, priority, handle);
}

// ------------------------------------------------------------------ the script

SessionState session;

namespace {
struct Page {
    const char *name;
    void (*open)();
};
const Page playPage{"strokeEngine.idle", play_controls::drawPlayControls};
const Page patternPage{"strokeEngine.pattern", pattern_controls::drawPatternControls};

using Script = std::function<void(int look)>;
const Script nothing = [](int) {};

// Opens `page` for so many looks. `script` runs before each of them. Returns
// the speed after each look.
std::vector<float> stay(const Page &page, int looks, const Script &script = nothing) {
    std::vector<float> speeds;
    afterLook = [&] {
        speeds.push_back(settings.speed);
        const int next = static_cast<int>(speeds.size());
        if (next == looks) states.open.clear();
        else script(next);
    };
    states.open = page.name;
    script(0);
    page.open();
    return speeds;
}

// A turn of the knob within so many looks, 8 ms each.
Script turn(float from, float to, int looks) {
    return [=](int look) { knob = from + (to - from) * std::min(look + 1, looks) / looks; };
}

// What nimble.cpp does with a speed from an app.
void appSends(float percent) { writeBleSpeed(percent, true); }

// Stroke Engine plays at an app's Speed 60, the knob is at 80 %.
void appPlays(bool knobIsLimit = false) {
    settings = {};
    session = {};
    bleState = {};
    bleState.hasActiveConnection = true;
    USE_SPEED_KNOB_AS_LIMIT = knobIsLimit;
    knobLimit::startedAtMachine();
    knob = 80;
    appSends(60);
    TEST_ASSERT_EQUAL_FLOAT(knobIsLimit ? 48 : 60, stay(playPage, 30).back());
}

void onEveryLook(float expected, const std::vector<float> &speeds, const char *when) {
    for (const float speed : speeds) TEST_ASSERT_EQUAL_FLOAT_MESSAGE(expected, speed, when);
}
}  // namespace

void setUp() {
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([] { return nowMs; });
}
void tearDown() {}

// ------------------------------------------------------------------- the tests

// The app asks for 60 %. A knob at 15 % lets it have 15 % of that: 9 %.
void test_a_knob_turned_down_holds_the_app_at_its_share() {
    appPlays();
    TEST_ASSERT_EQUAL_FLOAT(9, stay(playPage, 200, turn(80, 15, 60)).back());
    onEveryLook(9, stay(patternPage, 500), "pattern page");
    onEveryLook(9, stay(playPage, 200), "play page again");
}

void test_speed_from_the_knob_down_to_zero() {
    appPlays();
    float before = 60;
    for (const float speed : stay(patternPage, 200, turn(80, 0, 60))) {
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(before, speed);
        before = speed;
    }
    TEST_ASSERT_EQUAL_FLOAT(0, before);
    onEveryLook(0, stay(playPage, 200), "play page again");
    // And up again, as on the play page: 20 % of the app's 60.
    TEST_ASSERT_EQUAL_FLOAT(12, stay(patternPage, 200, turn(0, 20, 30)).back());
    // All the way up gives the app its speed back.
    TEST_ASSERT_EQUAL_FLOAT(60, stay(patternPage, 200, turn(20, 100, 60)).back());
}

void test_a_knob_at_rest_leaves_the_app_its_speed() {
    for (const float rest : {0.0f, 30.0f, 80.0f}) {
        appPlays();
        knob = rest;
        settings.speedKnob = rest;
        knobLimit::startedAtMachine();  // it rested there from the start
        // It reads up to 1 % differently from look to look.
        onEveryLook(60, stay(patternPage, 500, [&](int look) { knob = rest + (look % 3) * 0.5f; }), "pattern page");
    }
}

// A new speed from the app doesn't end the limit: it gets 15 % of that too.
void test_speed_from_an_app_while_the_knob_holds_it_back() {
    appPlays();
    stay(playPage, 200, turn(80, 15, 60));
    onEveryLook(0, stay(patternPage, 100, [](int look) { if (look == 0) appSends(0); }), "Stop");
    onEveryLook(4.5f, stay(patternPage, 100, [](int look) { if (look == 0) appSends(30); }), "Speed 30");
}

void test_stop_from_an_app() {
    for (const Page &page : {playPage, patternPage}) {
        for (int at = 0; at < 60; ++at) {
            appPlays();
            const Script down = turn(80, 15, 60);
            const auto speeds = stay(page, 200, [&](int look) {
                down(look);
                if (look == at) appSends(0);
            });
            for (int look = at; look < 200; ++look)
                TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speeds[look], page.name);
        }
    }
}

void test_a_knob_that_is_the_limit_works_as_before() {
    appPlays(true);
    TEST_ASSERT_EQUAL_FLOAT(48, stay(patternPage, 100).back());
    TEST_ASSERT_EQUAL_FLOAT(12, stay(patternPage, 200, turn(80, 20, 60)).back());
    TEST_ASSERT_EQUAL_FLOAT(12, stay(playPage, 200).back());
    TEST_ASSERT_EQUAL_FLOAT(0, stay(patternPage, 200, turn(20, 0, 60)).back());
    TEST_ASSERT_EQUAL_FLOAT(60, stay(patternPage, 200, turn(0, 100, 60)).back());
}

void test_the_knob_has_the_speed_after_the_controller_left() {
    appPlays();
    bleState.hasActiveConnection = false;
    appSends(0);  // the ramp of a lost controller ends there
    onEveryLook(0, stay(patternPage, 100), "the knob is still up");
    TEST_ASSERT_EQUAL_FLOAT(0, stay(patternPage, 100, turn(80, 0, 60)).back());
    TEST_ASSERT_EQUAL_FLOAT(25, stay(patternPage, 200, turn(0, 25, 60)).back());
}

// Whatever the knob and the app do, both pages ask for the same speed.
void test_both_pages_play_at_the_same_speed() {
    std::mt19937 chance(3926);
    const auto one = [&](int in) { return chance() % in == 0; };
    int differs = 0;
    for (int game = 0; game < 2000; ++game) {
        appPlays(one(4));
        struct Event {
            float knob;
            std::optional<float> app;
            std::optional<bool> limit;
            bool leaves;
        };
        std::vector<Event> events;
        float at = knob, to = knob, step = 0;
        for (int look = 0; look < 400; ++look) {
            if (one(60)) {
                to = one(4) ? 0 : chance() % 101;
                step = std::max(0.02f, std::fabs(to - at) / (5 + chance() % 200));
            }
            at = to > at ? std::min(to, at + step) : std::max(to, at - step);
            Event event{at, {}, {}, one(2000)};
            if (one(80)) event.app = one(3) ? 0 : chance() % 101;
            if (one(400)) event.limit = one(2);
            events.push_back(event);
        }
        const auto settingsBefore = settings;
        const auto bleBefore = bleState;
        const bool limitBefore = USE_SPEED_KNOB_AS_LIMIT;
        const auto handBefore = knobLimit::hand;
        const uint32_t startMs = nowMs;
        const auto play = [&](const Page &page) {
            settings = settingsBefore;
            bleState = bleBefore;
            USE_SPEED_KNOB_AS_LIMIT = limitBefore;
            knobLimit::hand = handBefore;
            // The play page waits 100 ms before its first look. Both pages see
            // the same knob at the same time.
            nowMs = startMs + (page.open == playPage.open ? 0 : 100);
            return stay(page, 400, [&](int look) {
                const Event &event = events[look];
                knob = event.knob;
                if (event.limit) USE_SPEED_KNOB_AS_LIMIT = *event.limit;
                if (event.app) appSends(*event.app);
                if (event.leaves) {
                    bleState.hasActiveConnection = false;
                    appSends(0);
                }
            });
        };
        if (play(playPage) != play(patternPage)) ++differs;
    }
    TEST_ASSERT_EQUAL_INT(0, differs);
}

// The knob on the two points of the stroke (docs/stroke-points.md): only a turn
// of the knob changes them, and at the other point it stops.
void test_the_knob_on_the_nearest_point() {
    const float railMm = 200;
    calibration.measuredStrokeSteps = railMm * Config::Driver::stepsPerMM;
    appPlays();
    play_controls::togglePointsKnob();
    TEST_ASSERT_TRUE(play_controls::knobSetsPoints());
    const auto stands = [](float nearest, float deepest) {
        float now;
        TEST_ASSERT_TRUE(play_controls::readPoint(stroke_points::Point::Nearest, now));
        TEST_ASSERT_FLOAT_WITHIN(0.01f, nearest, now);
        TEST_ASSERT_TRUE(play_controls::readPoint(stroke_points::Point::Deepest, now));
        TEST_ASSERT_FLOAT_WITHIN(0.01f, deepest, now);
    };
    stay(playPage, 200, [&](int look) {
        if (look == 0) {
            TEST_ASSERT_TRUE(play_controls::setRemotePoint(stroke_points::Point::Deepest, 80));
            TEST_ASSERT_TRUE(play_controls::setRemotePoint(stroke_points::Point::Nearest, 37.4f));
        }
        if (look == 50) {
            stands(37.4f, 80);  // the knob shows 37 and writes nothing back
            TEST_ASSERT_EQUAL(37, encoder.value);
            encoder.value = 60;
        }
        if (look == 100) {
            stands(60, 80);
            encoder.value = 95;
        }
        if (look == 150) {
            stands(80 - stroke_points::minGap, 80);
            TEST_ASSERT_EQUAL(80 - stroke_points::minGap, encoder.value);
        }
    });
    play_controls::togglePointsKnob();
    calibration = {};
}

void test_asked_speed() {
    const auto asked = [](float knob, std::optional<float> app, bool knobInCharge, bool appSpokeLast) {
        return knob_limit::machineSpeed({.knob = knob, .asked = app, .capped = knobInCharge,
                                         .heldLevel = std::nullopt, .controllerSpokeLast = appSpokeLast});
    };
    TEST_ASSERT_EQUAL_FLOAT(70, asked(70, std::nullopt, true, true));
    TEST_ASSERT_EQUAL_FLOAT(70, asked(70, std::nullopt, false, true));
    TEST_ASSERT_EQUAL_FLOAT(35, asked(70, 50, true, true));
    TEST_ASSERT_EQUAL_FLOAT(35, asked(70, 50, true, false));
    TEST_ASSERT_EQUAL_FLOAT(50, asked(70, 50, false, true));
    TEST_ASSERT_EQUAL_FLOAT(20, asked(20, 50, false, false));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_knob_turned_down_holds_the_app_at_its_share);
    RUN_TEST(test_speed_from_the_knob_down_to_zero);
    RUN_TEST(test_a_knob_at_rest_leaves_the_app_its_speed);
    RUN_TEST(test_speed_from_an_app_while_the_knob_holds_it_back);
    RUN_TEST(test_stop_from_an_app);
    RUN_TEST(test_a_knob_that_is_the_limit_works_as_before);
    RUN_TEST(test_the_knob_has_the_speed_after_the_controller_left);
    RUN_TEST(test_both_pages_play_at_the_same_speed);
    RUN_TEST(test_the_knob_on_the_nearest_point);
    RUN_TEST(test_asked_speed);
    return UNITY_END();
}
