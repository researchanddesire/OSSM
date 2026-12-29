// The Force Limit over more than one mode, in simulated time: the real
// services/forceLimit.cpp reads a rod and sets the cap of the servo that drives
// it. A body may hold the rod. The servo pushes it with up to its cap then.

#define CONFIG_IDF_TARGET_ESP32 1  // the board whose HAT writes to the servo
#define IRAM_ATTR

#include <Arduino.h>
#undef abs
#undef min
#undef max
#undef round
#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <utility>

namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
struct SilentSerial {
    template <class... Values> void printf(const char *, const Values &...) {}
    template <class Value> void print(const Value &) {}
    template <class Value> void println(const Value &) {}
} silentSerial;
void run(uint32_t ms);
}  // namespace
#define millis simulatedMillis
#define Serial silentSerial

// --------------------------------------------- what it asks of the firmware

struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#undef ESP_LOGE
#define ESP_LOGE(...) ((void)0)
#define pdMS_TO_TICKS(ms) (ms)
inline void vTaskDelay(uint32_t ms) { run(ms); }

namespace {
constexpr float stepsPerMm = 20;

// The move that runs: from where it is to `target`, at `speed`. Extension
// counts up.
struct {
    float mm = 0, target = 0, speed = 0;
    bool runs() const { return mm != target; }
} command;
}  // namespace

// services/stepper.h: the frame that the mode counts in. The Native one is
// 6 mm off and counts the other way round.
enum class StepperFrame { Native, StrokeEngine } stepperFrame = StepperFrame::StrokeEngine;
float inFrame(float mm) { return stepperFrame == StepperFrame::Native ? -(mm + 6) : mm; }

// The pulse engine
#define FASTACCELSTEPPER_H
class FastAccelStepper {
public:
    int32_t getCurrentPosition() const { return std::lround(inFrame(command.mm) * stepsPerMm); }
    int32_t targetPos() const { return std::lround(inFrame(command.target) * stepsPerMm); }
    bool isRunning() const { return command.runs(); }
    bool isRampGeneratorActive() const { return command.runs(); }
    uint32_t getSpeedInMilliHz() const { return command.speed * stepsPerMm * 1000; }
    int32_t getCurrentSpeedInMilliHz() const { return command.runs() ? getSpeedInMilliHz() : 0; }
    uint32_t getAcceleration() const { return 5000 * stepsPerMm; }
} pulses;
FastAccelStepper *getMotorPulseStepper() { return &pulses; }

// services/stepper.h, services/motorMotion.h
#define SOFTWARE_STEPPER_H
#include "MotionAxis.h"
#include "services/motorMotion.h"
MotionAxis *stepper = nullptr;
uint32_t motorGuardedSpeedHz() { return command.speed * stepsPerMm; }

#include "ossm/state/settings.h"
#include "services/driveGuard.h"
#include "services/leadLimit.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
SettingPercents settings{};
void driveGuard::setBraking(bool) {}
bool leadLimit::due() { return false; }
void leadLimit::tick(uint32_t, bool, uint32_t, float, float, uint32_t, float, bool) {}
bool motorHomingSessionActive() { return false; }
bool motor::hasHat() { return true; }

// ------------------------------------------------------- the rod and its servo

#include "../../src/services/forceLimit.cpp"

namespace {
constexpr float volts = 36;
constexpr uint16_t ownCap = 600;

// The servo's cap goes over the bus as the HAT's reader sends it.
struct {
    OssmHatOutputCap cap;
    drive_cap::Writer writer;
    bool answers = true;
} bus;

struct {
    float mm = 0;
    float bodyMm = 1e9;  // where a body holds it
    // What came with the last reading.
    MotorPositionSample reading;
    // The highest cap the servo had while the body held the rod.
    uint16_t pushedWith = 0;
    bool held() const { return mm >= bodyMm && command.mm > mm + 0.5f; }
} rod;

std::function<void()> whileReading;
void (*timerComes)(void *) = nullptr;

// How the mode moves the rod: out to `farMm` and back, for as long as it plays.
struct {
    bool plays = false;
    float farMm = 80, speed = 100;
} mode;

void moveOneMs() {
    if (mode.plays) {
        // What the strokes do when the Force Limit has them wait: the command
        // stays where it is, then goes back.
        if (forceLimit::takeYield()) command.target = command.mm;
        if (!command.runs()) command.target = command.mm > 1 ? 0 : mode.farMm;
        command.speed = mode.speed;
    }
    const float step = command.speed / 1000, left = command.target - command.mm;
    command.mm += std::max(-step, std::min(step, left));
    if (std::fabs(left) <= step) command.mm = command.target;
    // A free rod trails its command by some 17 ms.
    rod.mm = std::min(rod.bodyMm, rod.mm + (command.mm - rod.mm) / 17);
    if (rod.held()) rod.pushedWith = std::max(rod.pushedWith, bus.cap.known);
}

void run(uint32_t ms) {
    for (const uint32_t end = nowMs + ms; nowMs != end;) {
        ++nowMs;
        moveOneMs();
        if (bus.answers && nowMs % 20 == 0)
            rod.reading = {rod.mm, volts, nowMs, rod.reading.sequence + 1};
        if (bus.answers && bus.writer.due(bus.cap.wanted, bus.cap.known, false, nowMs)) {
            bus.cap.known = bus.cap.wanted;
            ++bus.cap.writes;
            bus.writer.attempted(true, nowMs);
        }
        if (timerComes != nullptr && nowMs % 5 == 0) timerComes(nullptr);
    }
}
}  // namespace

esp_err_t esp_timer_create(const esp_timer_create_args_t *arguments, esp_timer_handle_t *timer) {
    static int theTimer;
    timerComes = arguments->callback;
    *timer = &theTimer;
    return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t, uint64_t) { return ESP_OK; }

OssmHatOutputCap getOssmHatOutputCap() { return bus.cap; }
void requestOssmHatOutputCap(uint16_t value, bool) { bus.cap.wanted = value; }
void requestOssmHatOutputCapRewrite() {}
void requestOssmHatFollowingError(bool) {}
OssmHatBusMode getOssmHatBusMode() { return OssmHatBusMode::StepDir; }
bool readMotorPositionSample(MotorPositionSample &out) {
    if (const auto then = std::exchange(whileReading, nullptr)) then();
    out = rod.reading;
    out.positionMm = inFrame(out.positionMm);
    return bus.answers;
}
bool readOssmHatTelemetry(OssmHatTelemetry &) { return false; }

// ------------------------------------------------------------------ the tests

namespace {
using std::fabs;

// A mode opens, at rest: its speed is still 0. The Force Limit is at 100 (off)
// in all of them but Warm Up.
void open(float force) {
    settings.force = force;
    forceLimit::restart();
}
void play() { mode.plays = true; }
// Stop, which leads to the menu.
void stop() {
    mode.plays = false;
    command.target = command.mm;
    forceLimit::rest();
}
// Until the body has held the rod for a while, and the command waits ahead.
void runUntilHeld() {
    for (int ms = 0; ms < 5000 && !(rod.held() && forceLimit::status().pressing); ++ms) run(1);
    TEST_ASSERT_TRUE(rod.held());
    run(50);
    TEST_ASSERT_TRUE(rod.held());
}
// The highest cap that the servo has pushed the body with, in `ms` from now.
uint16_t pushedWith(uint32_t ms) {
    rod.pushedWith = 0;
    run(ms);
    return rod.pushedWith;
}
// A setting, and the cap that it comes to at this speed.
constexpr float someForce = 20;
constexpr uint16_t limitedCap = 100;
}  // namespace

void setUp() {
    // The rod is free, nothing plays, and the servo has its own cap.
    rod.bodyMm = 1e9;
    stepperFrame = StepperFrame::StrokeEngine;
    bus.answers = true;
    bus.cap.possible = true;
    bus.cap.baudRate = 115200;
    if (bus.cap.known == 0) bus.cap.known = ownCap;
    forceLimit::begin();
    TEST_ASSERT_TRUE(forceLimit::available());
    stop();
    command.target = 0;
    run(3000);
    TEST_ASSERT_EQUAL_UINT16(ownCap, bus.cap.known);
}
void tearDown() {}

void test_cap_bounds_the_push_in_a_mode() {
    rod.bodyMm = 40;
    open(someForce);
    play();
    runUntilHeld();
    TEST_ASSERT_EQUAL_UINT16(limitedCap, pushedWith(5000));
}

void test_servo_gets_its_own_cap_back_after_a_mode() {
    open(someForce);
    play();
    run(500);
    TEST_ASSERT_EQUAL_UINT16(limitedCap, bus.cap.known);
    stop();
    run(500);
    TEST_ASSERT_EQUAL_UINT16(ownCap, bus.cap.known);
}

// Stop while a body holds the rod, and another mode, or the same one again,
// before the rod is free. The body feels no more than before, whether the mode
// plays at once or waits for its speed.
void test_cap_stays_when_a_mode_starts_on_a_held_rod() {
    for (const float force : {someForce, 100.0f}) {
        for (const int waits : {0, 2000}) {
            setUp();
            rod.bodyMm = 40;
            open(someForce);
            play();
            runUntilHeld();
            stop();
            TEST_ASSERT_LESS_OR_EQUAL_UINT16(limitedCap, pushedWith(300));
            open(force);
            TEST_ASSERT_LESS_OR_EQUAL_UINT16(limitedCap, pushedWith(waits));
            TEST_ASSERT_TRUE(rod.held());
            play();
            // Back, away from the body.
            TEST_ASSERT_LESS_OR_EQUAL_UINT16(limitedCap, pushedWith(100));
            TEST_ASSERT_FALSE(rod.held());
            run(400);
            // With the limit off the servo has its own cap again.
            if (force == 100) TEST_ASSERT_EQUAL_UINT16(ownCap, bus.cap.known);
        }
    }
}

// Stroke Engine and Warm Up count in one frame, Simple Penetration and Streaming
// in the other. The next mode's own task sets it, a moment after the mode has
// opened, and that is no way for the rod to go.
void test_cap_stays_when_the_next_mode_counts_in_the_other_frame() {
    for (const auto from : {StepperFrame::StrokeEngine, StepperFrame::Native}) {
        for (const int later : {0, 1, 2, 3, 4, 6, 10, 20}) {
            for (int phase = 0; phase < 20; ++phase) {  // of the readings
                setUp();
                stepperFrame = from;
                rod.bodyMm = 40;
                open(someForce);
                play();
                runUntilHeld();
                stop();
                run(300 + phase);
                open(100);
                run(later);
                stepperFrame = from == StepperFrame::Native ? StepperFrame::StrokeEngine : StepperFrame::Native;
                TEST_ASSERT_LESS_OR_EQUAL_UINT16(limitedCap, pushedWith(300));
                TEST_ASSERT_TRUE(rod.held());
                rod.bodyMm = 1e9;
                run(500);
                TEST_ASSERT_EQUAL_UINT16(ownCap, bus.cap.known);
            }
        }
    }
}

// The menu, while the HAT's readings stop for a moment. What they showed before
// is not known any more when they go on.
void test_cap_stays_on_a_held_rod_when_the_readings_pause() {
    rod.bodyMm = 40;
    open(someForce);
    play();
    runUntilHeld();
    stop();
    run(100);
    bus.answers = false;
    run(500);
    bus.answers = true;
    TEST_ASSERT_LESS_OR_EQUAL_UINT16(limitedCap, pushedWith(2000));
    TEST_ASSERT_TRUE(rod.held());
    rod.bodyMm = 1e9;
    run(500);
    TEST_ASSERT_EQUAL_UINT16(ownCap, bus.cap.known);
}

// The next mode opens while the last one's cap is being handed back, as an app
// may ask for it: between two readings, or while the reading timer works on one.
void test_next_mode_has_the_cap_however_soon_it_opens() {
    for (const bool duringReading : {false, true}) {
        for (int pause = 0; pause <= 60; pause += 5) {
            setUp();
            open(someForce);
            play();
            run(500);
            stop();
            run(pause);
            if (duringReading) whileReading = [] { open(someForce); };
            else open(someForce);
            run(1000);
            rod.bodyMm = 40;
            play();
            runUntilHeld();
            TEST_ASSERT_EQUAL_UINT16(limitedCap, pushedWith(500));
        }
    }
}

// Pressure Hold, Find Depth and Teach set the cap themselves.
void test_pressure_cap_can_be_set_right_after_a_mode() {
    open(someForce);
    play();
    run(500);
    stop();
    TEST_ASSERT_TRUE(forceLimit::armPressureCap());
    run(1000);
    forceLimit::setPressureCapPercent(8);
    run(200);
    TEST_ASSERT_TRUE(forceLimit::pressureCapInForce());
    TEST_ASSERT_LESS_THAN_UINT16(limitedCap, bus.cap.known);
    forceLimit::setPressureCapPercent(NAN);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_cap_bounds_the_push_in_a_mode);
    RUN_TEST(test_servo_gets_its_own_cap_back_after_a_mode);
    RUN_TEST(test_cap_stays_when_a_mode_starts_on_a_held_rod);
    RUN_TEST(test_cap_stays_when_the_next_mode_counts_in_the_other_frame);
    RUN_TEST(test_cap_stays_on_a_held_rod_when_the_readings_pause);
    RUN_TEST(test_next_mode_has_the_cap_however_soon_it_opens);
    RUN_TEST(test_pressure_cap_can_be_set_right_after_a_mode);
    return UNITY_END();
}
