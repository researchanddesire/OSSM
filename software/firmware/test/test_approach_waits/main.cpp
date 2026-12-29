// Pressure Hold and Find Depth lower the servo's force limit and wait until the
// servo has confirmed it, before the carriage goes out. Here somebody changes
// their mind during that wait. The real tasks of both run (pressure_hold.cpp
// and find_depth.cpp); a script turns the knob, lets go and leaves.

#define CONFIG_IDF_TARGET_ESP32 1  // the board whose HAT writes to the servo

#include <Arduino.h>
#undef abs
#undef round
#undef min
#undef max
#include <unity.h>

#include <freertos/FreeRTOS.h>

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "encoder_click.h"
#include "ui.h"

// ------------------------------------------ what the modes ask of the firmware

namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
struct SilentSerial {
    template <class Value> void println(const Value &) {}
    template <class... Values> void printf(const char *, const Values &...) {}
} silentSerial;
}  // namespace
#define millis simulatedMillis
#define Serial silentSerial

// utils/StrokeEngineHelper.h
#define STROKE_ENGINE_HELPER_H
enum PlayControls { STROKE, DEPTH, SENSATION, BUFFER, FORCE };

// services/board.h
#define OSSM_SOFTWARE_BOARD_H
bool USE_SPEED_KNOB_AS_LIMIT = true;
float knob = 0;
float pollSpeedKnobPercent() { return knob; }

// ossm/state/state.h: only which mode is open.
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
#include "ossm/Events.h"
struct {
    std::string open;
    template <class Name>
    bool is(const boost::sml::front::state<Name> &) { return open == Name::c_str(); }
    // The modes only say here that they have ended.
    template <class Event>
    void process_event(const Event &) { open.clear(); }
} states, *stateMachine = &states;

#define OSSM_STATE_MENU_H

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
void xSemaphoreGive(SemaphoreHandle_t) {}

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

// services/tasks.h: the mode runs until it ends.
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
constexpr int operationTaskCore = 0;
bool startOperation(TaskFunction_t task, const char *, uint32_t, TaskHandle_t *, void *context, BaseType_t,
                    UBaseType_t) {
    task(context);
    return true;
}
}  // namespace Tasks

// services/stepper.h: the carriage does what it is told, at once at full speed.
#define SOFTWARE_STEPPER_H
#include "constants/Config.h"
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine };
void stepperTranslateFrame(StepperFrame) {}
bool enableMotorOutputs() { return true; }
struct {
    double at = 0, target = 0, stepsPerMs = 0;
    int movesOut = 0;  // outwards counts down
    void setDirectionPin(uint8_t, bool) {}
    void setSpeedInHz(uint32_t hz) { stepsPerMs = hz / 1000.0; }
    void setAcceleration(int32_t) {}
    int8_t moveToForOwner(int32_t position, uint64_t, bool (*)(uint64_t), bool) {
        if (position < at) ++movesOut;
        target = position;
        return 0;
    }
    void stopMoveForOwner(uint64_t, bool (*)(uint64_t)) { target = at; }
    bool isRunning() const { return at != target; }
    int32_t getCurrentPosition() const { return static_cast<int32_t>(std::lround(at)); }
    void runMs(uint32_t ms) {
        const double most = stepsPerMs * ms, left = target - at;
        at = std::fabs(left) <= most ? target : at + (left < 0 ? -most : most);
    }
} axis, *stepper = &axis;

#include "services/motorSafety.h"
// Closed from outside, a mode has no say over the motor any more.
bool motorSafetyEventCurrent(uint64_t) { return !states.open.empty(); }
bool motorSafetyCanEnableOutputs() { return true; }
bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() { return {}; }

#include "services/motorFeedback.h"
bool readMotorPositionSample(MotorPositionSample &sample) {
    sample.positionMm = static_cast<float>(axis.at / Config::Driver::stepsPerMM);
    return true;
}

#include "services/ossmHat.h"
OssmHatBusMode getOssmHatBusMode() { return OssmHatBusMode::StepDir; }
OssmHatOutputCap getOssmHatOutputCap() { return {}; }
bool readOssmHatDriveConfig(OssmHatDriveConfig &) { return false; }
void requestOssmHatDriveConfigRead() {}

// services/forceLimit.h: the servo takes a while to confirm a limit. Nothing is
// in the way of the carriage.
#include "services/forceLimit.h"
namespace {
constexpr uint32_t confirmsAfterMs = 200;
uint32_t askedAtMs = 0;
}  // namespace
namespace forceLimit {
bool armPressureCap() { return true; }
void setPressureCapPercent(float) { askedAtMs = nowMs; }
void endPressureCap(float percent) { setPressureCapPercent(percent); }
void rewritePressureCap() {}
bool pressureCapInForce() { return nowMs - askedAtMs >= confirmsAfterMs; }
uint16_t pressureCapRegister() { return 0; }
int guardPercent() { return 100; }
ForceReading forceReading() {
    ForceReading reading;
    reading.available = true;
    reading.atMs = reading.sequence = nowMs;
    return reading;
}
Status status() { return {}; }
}  // namespace forceLimit

// services/stiffness.h: a change is written for so long.
#include "services/stiffness.h"
namespace {
constexpr uint32_t stiffnessMs = 300;
uint32_t stiffnessUntilMs = 0;
}  // namespace
stiffness::Status stiffness::status() {
    Status status;
    status.pending = nowMs < stiffnessUntilMs;
    return status;
}

#include "services/driveGuard.h"
namespace driveGuard {
void headerText(char *out, unsigned) { out[0] = '\0'; }
Stop takeStop() { return Stop::None; }
void putBackStop(Stop) {}
}  // namespace driveGuard
#include "ossm/pages/health.h"
bool pages::endPlayForDriveGuard() { return false; }

#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
BLEState bleState;
CalibrationState calibration;
SessionState session;
SettingPercents settings{};
void logHomeDropped(const char *) {}

#include "../../src/ossm/find_depth/find_depth.cpp"
#include "../../src/ossm/pressure_hold/pressure_hold.cpp"

// ------------------------------------------------------------------ the script

namespace {
std::function<void()> everyMs;
void pass(uint32_t ms) {
    for (; ms > 0; --ms) {
        ++nowMs;
        axis.runMs(1);
        everyMs();
    }
}
}  // namespace

TickType_t xTaskGetTickCount() { return nowMs; }
void vTaskDelay(TickType_t ticks) { pass(ticks); }
void vTaskDelayUntil(TickType_t *wake, TickType_t period) {
    *wake += period;
    pass(*wake - nowMs);
}
void vTaskDelete(TaskHandle_t) {}

namespace {
struct Mode {
    const char *name, *state;
    void (*open)();
    void (*go)();  // what makes it go out
    void (*leave)();
    uint32_t waitMs;  // from there to the first move
};
const Mode pressureHold{"Pressure Hold", "pressureHold.idle", pressure_hold::start, [] { knob = 50; },
                        [] { pressure_hold::leave(false); }, confirmsAfterMs};
const Mode findDepth{"Find Depth", "findDepth.idle", find_depth::start, find_depth::press, find_depth::leave,
                     stiffnessMs + confirmsAfterMs};

constexpr uint32_t goMs = 500;

using Script = std::function<void(uint32_t ms)>;
const Script nothing = [](uint32_t) {};

// Opens the mode and has it go out after 0.5 s. `script` is asked every ms from
// then on, `forMs` long. True if the mode has ended by itself by then.
bool stay(const Mode &mode, const Script &script, uint32_t forMs = 1500) {
    axis = {};
    knob = 0;
    settings = {};
    calibration.measuredStrokeSteps = 200 * Config::Driver::stepsPerMM;
    const uint32_t from = nowMs;
    stiffnessUntilMs = from + goMs + stiffnessMs;
    bool ended = true;
    everyMs = [&, from] {
        const uint32_t ms = nowMs - from;
        if (ms == goMs) mode.go();
        if (ms >= goMs) script(ms - goMs);
        if (ms == goMs + forMs && !states.open.empty()) {
            ended = false;
            states.open.clear();
        }
    };
    states.open = mode.state;
    mode.open();
    return ended;
}
}  // namespace

void setUp() {}
void tearDown() {}

// ------------------------------------------------------------------- the tests

void test_both_go_out_after_the_wait() {
    for (const Mode *mode : {&pressureHold, &findDepth}) {
        TEST_ASSERT_FALSE_MESSAGE(stay(*mode, nothing, mode->waitMs - 20), mode->name);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, axis.movesOut, mode->name);
        TEST_ASSERT_FALSE_MESSAGE(stay(*mode, nothing), mode->name);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, axis.movesOut, mode->name);
        TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(-10 * Config::Driver::stepsPerMM, axis.at, mode->name);
    }
}

// At any moment of it: the carriage stays where it is.
void test_leaving_during_the_wait() {
    for (const Mode *mode : {&pressureHold, &findDepth})
        for (uint32_t ms = 0; ms < mode->waitMs; ms += 5) {
            char what[48];
            std::snprintf(what, sizeof what, "%s, left after %u ms", mode->name, static_cast<unsigned>(ms));
            TEST_ASSERT_TRUE_MESSAGE(stay(*mode, [&](uint32_t now) {
                if (now == ms) mode->leave();
            }), what);
            TEST_ASSERT_EQUAL_INT_MESSAGE(0, axis.movesOut, what);
        }
}

void test_pressure_hold_the_knob_at_zero_or_let_go_during_the_wait() {
    for (const bool letGo : {false, true})
        for (uint32_t ms = 0; ms < pressureHold.waitMs; ms += 5) {
            char what[48];
            std::snprintf(what, sizeof what, "%s after %u ms", letGo ? "let go" : "knob at 0", static_cast<unsigned>(ms));
            TEST_ASSERT_FALSE_MESSAGE(stay(pressureHold, [&](uint32_t now) {
                if (now != ms) return;
                if (letGo) pressure_hold::release();
                else knob = 0;
            }), what);
            TEST_ASSERT_EQUAL_INT_MESSAGE(0, axis.movesOut, what);
        }
}

// It is no fault: the knob up again is enough.
void test_pressure_hold_goes_out_when_the_knob_comes_up_again() {
    stay(pressureHold, [](uint32_t now) {
        if (now == 100) knob = 0;
        if (now == 500) knob = 50;
    });
    TEST_ASSERT_EQUAL_INT(1, axis.movesOut);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_both_go_out_after_the_wait);
    RUN_TEST(test_leaving_during_the_wait);
    RUN_TEST(test_pressure_hold_the_knob_at_zero_or_let_go_during_the_wait);
    RUN_TEST(test_pressure_hold_goes_out_when_the_knob_comes_up_again);
    return UNITY_END();
}
