// What a session of Simple Penetration plays. The mode's real loop
// (simple_penetration.cpp) moves a carriage on a rail. Time passes in the
// loop's own waits.

#include <Arduino.h>
#undef abs
#undef round
#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <utility>

#include "MotionAxis.h"

namespace {
constexpr double stepsPerMm = 20;
constexpr double railMm = 160;

// Counts down on its way out, as this mode does. A new speed counts from the
// next target on, as in the pulse library.
class Motor : public MotionAxis {
public:
    double outMm() const { return -at_ / stepsPerMm; }
    void home() { at_ = 0; }
    void pass(double ms) {
        const double way = target_ - at_;
        const double most = hz_ * ms / 1000;
        at_ += running_ ? std::clamp(way, -most, most) : 0;
        if (stopping_ > 0 && (stopping_ -= ms) <= 0) running_ = false;
    }
    // How long a stop lasts, and whether a running stroke got a softer brake
    // or a new target cut a stop short.
    double stopMs = 0;
    bool softer = false, cut = false;

    int8_t setSpeedInHz(uint32_t speed) override { nextHz_ = speed; return 0; }
    int8_t setAcceleration(int32_t acceleration) override { nextBrake_ = acceleration; return 0; }
    int8_t moveTo(int32_t position, bool) override {
        softer |= isRunning() && nextBrake_ < brake_;
        cut |= stopping_ > 0;
        stopping_ = 0;
        target_ = position;
        hz_ = nextHz_;
        brake_ = nextBrake_;
        running_ = true;
        return 0;
    }
    bool isRunning() override { return running_ && target_ != at_; }
    int32_t getCurrentPosition() override { return static_cast<int32_t>(std::lround(at_)); }
    void stopMove() override {
        if (stopping_ > 0) return;
        stopping_ = isRunning() ? stopMs : 0;
        running_ = stopping_ > 0;
    }
    void forceStop() override { running_ = false; stopping_ = 0; }

    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return false; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { return true; }
    bool disableOutputs() override { return true; }
    uint32_t getAcceleration() override { return 0; }
    uint32_t getSpeedInMilliHz() override { return 0; }
    void applySpeedAcceleration() override {}
    int8_t move(int32_t, bool) override { return 0; }
    void setCurrentPosition(int32_t) override {}
    void forceStopAndNewPosition(int32_t) override {}

private:
    double at_ = 0, target_ = 0, hz_ = 0, nextHz_ = 0, stopping_ = 0;
    int32_t brake_ = 0, nextBrake_ = 0;
    bool running_ = false;
} motor;

// What the person does, asked every millisecond. The session ends with false.
std::function<bool()> person;
bool plays = false;
uint32_t now = 0;
}  // namespace

// ------------------------------------------- what the loop asks of the firmware

using TaskHandle_t = void *;
using TaskFunction_t = void (*)(void *);
#define configMINIMAL_STACK_SIZE 768
#undef ESP_LOGV
#define ESP_LOGV(...) ((void)0)
inline void vTaskDelete(TaskHandle_t) {}
uint32_t nowMs = 0;
#define millis() nowMs
inline void vTaskDelay(uint32_t ms) {
    for (; ms > 0 && plays; --ms) {
        ++nowMs;
        motor.pass(1);
        ++now;
        plays = person();
    }
}

// services/stepper.h
#define SOFTWARE_STEPPER_H
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine };
MotionAxis *stepper = &motor;
void stepperTranslateFrame(StepperFrame) {}
bool enableMotorOutputs() { return true; }

// services/tasks.h: the mode's task runs until its session ends.
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
TaskHandle_t runSimplePenetrationTaskH = nullptr;
bool startOperation(TaskFunction_t task, const char *, uint32_t, TaskHandle_t *, void *context) {
    task(context);
    return true;
}
}  // namespace Tasks

// services/communication: only included.
#define OSSM_NIMBLE_H
#define OSSM_COMMUNICATION_QUEUE_H

// ossm/state
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
#include "ossm/Events.h"
struct {
    template <class State>
    bool is(const State &) { return plays; }
    template <class Event>
    void process_event(const Event &) {}
} simulatedStates, *stateMachine = &simulatedStates;

#define OSSM_STATE_SESSION_H
struct {
    int strokeCount = 0;
    double distanceMeters = 0;
} session;

#include "ossm/state/calibration.h"
#include "ossm/state/settings.h"
SettingPercents settings{};
CalibrationState calibration{};

// Whether the force limit asks for the end of the stroke, and whether the
// carriage waits there.
#include "services/forceLimit.h"
bool pressed = false, waits = false;
namespace forceLimit {
bool takeYield() { return std::exchange(pressed, false); }
bool yieldWaits() { return waits; }
void endStroke(uint64_t, bool (*)(uint64_t)) { motor.forceStop(); }
}  // namespace forceLimit

#include "services/motorSafety.h"
bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
bool motorSafetyCanEnableOutputs() { return true; }
bool motorSafetyEventCurrent(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() { return {}; }

#include "../../src/ossm/simple_penetration/simple_penetration.cpp"

// ------------------------------------------------------------------ the tests

namespace {
struct Played {
    double mostMm, leastMm, endMm;
};

// Speed and Stroke open at 0 (resetSettingsSimplePen). The person sets them in
// the mode, or so soon that the loop never sees the 0.
bool setsAtOnce = false;

// `goesOn` is asked every millisecond, and may set something else then.
Played play(float speed, float stroke, const std::function<bool()> &goesOn) {
    Played played{motor.outMm(), motor.outMm(), 0};
    const auto set = [&] {
        settings.speed = speed;
        settings.stroke = stroke;
    };
    settings = {};
    if (setsAtOnce) set();
    person = [&] {
        set();
        played.mostMm = std::max(played.mostMm, motor.outMm());
        played.leastMm = std::min(played.leastMm, motor.outMm());
        return goesOn();
    };
    plays = true;
    simple_penetration::startSimplePenetration();
    motor.forceStop();
    played.endMm = motor.outMm();
    return played;
}

Played playFor(int ms, float speed, float stroke) {
    return play(speed, stroke, [&ms] { return --ms > 0; });
}

// The session before: 20 % over the whole rail, closed half way out.
void playBefore(bool homedSince) {
    const Played before = play(20, 100, [] { return motor.outMm() < railMm / 2; });
    TEST_ASSERT_DOUBLE_WITHIN(0.5, railMm / 2, before.endMm);
    if (homedSince) motor.home();
}
}  // namespace

void setUp() {
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([] { return now; });
    motor.forceStop();
    motor.home();
    motor.stopMs = 0;
    motor.softer = motor.cut = false;
    calibration.isForward = false;
    calibration.measuredStrokeSteps = railMm * stepsPerMm;
    setsAtOnce = false;
    pressed = waits = false;
}
void tearDown() {}

void test_session_plays_the_stroke_that_is_set() {
    const Played played = playFor(5000, 20, 50);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0, played.leastMm);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm / 2, played.mostMm);
}

void test_next_session_plays_its_own_stroke() {
    for (const float stroke : {0.0f, 25.0f, 75.0f}) {
        playBefore(true);
        const Played played = playFor(5000, 20, stroke);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, 0, played.leastMm);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm * stroke / 100, played.mostMm);
    }
}

void test_next_session_begins_at_the_start_of_the_stroke() {
    for (const bool atOnce : {false, true}) {
        playBefore(false);
        setsAtOnce = atOnce;
        const double from = motor.outMm();
        const Played played = playFor(5000, 20, 0);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, from, played.mostMm);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, 0, played.endMm);
    }
}

void test_next_session_goes_at_its_own_speed_from_the_first_move() {
    playBefore(false);
    const double from = motor.outMm();
    const Played played = playFor(1000, 2, 0);
    const double mm = Config::Driver::maxSpeedMmPerSecond * 2 / 100;
    TEST_ASSERT_DOUBLE_WITHIN(2.5, from - mm, played.endMm);
}

void test_smaller_stroke_ends_the_stroke_on_its_way() {
    for (const float stroke : {30.0f, 50.0f}) {
        setUp();
        double most = 0;
        const Played played = play(20, 100, [&, ms = 0]() mutable {
            if (ms > 0 || motor.outMm() >= 60) ++ms;
            if (ms > 0) settings.stroke = stroke;
            if (ms > 2000) most = std::max(most, motor.outMm());
            return ms < 5000;
        });
        TEST_ASSERT_DOUBLE_WITHIN(1, std::max(60.0, railMm * stroke / 100), played.mostMm);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm * stroke / 100, most);
        TEST_ASSERT_DOUBLE_WITHIN(0.1, 0, played.leastMm);
        TEST_ASSERT_FALSE(motor.softer);
    }
}

// The person pauses at 60 mm, sets a smaller Stroke, and goes on.
void test_smaller_stroke_counts_after_a_pause() {
    for (const float stroke : {0.0f, 20.0f, 60.0f}) {
        setUp();
        double most = 0;
        play(20, 100, [&, ms = 0]() mutable {
            if (ms > 0 || motor.outMm() >= 60) ++ms;
            if (ms > 0 && ms < 1000) settings.speed = 0;
            if (ms > 500) settings.stroke = stroke;
            most = std::max(most, motor.outMm());
            return ms < 5000;
        });
        TEST_ASSERT_DOUBLE_WITHIN(1, std::max(60.0, railMm * stroke / 100), most);
    }
}

void test_larger_stroke_counts_from_the_next_one() {
    double first = 0;
    const Played played = play(20, 25, [&, ms = 0]() mutable {
        if (++ms > 120) settings.stroke = 75;
        if (ms < 350) first = std::max(first, motor.outMm());
        return ms < 5000;
    });
    TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm / 4, first);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm * 3 / 4, played.mostMm);
}

// The stroke began at 60 %. Its brake stays until it is over.
void test_shorter_stroke_keeps_its_brake() {
    play(60, 100, [&, ms = 0]() mutable {
        if (ms > 0 || motor.outMm() >= 60) ++ms;
        if (ms > 0) settings.speed = 3;
        if (ms > 20) settings.stroke = 40;
        return ms < 5000;
    });
    TEST_ASSERT_FALSE(motor.softer);
}

// New settings count on the way back: 600 mm/s before, 30 after.
void test_way_back_begins_at_the_speed_that_is_set() {
    for (const float stroke : {0.0f, 10.0f, 38.0f}) {
        setUp();
        motor.stopMs = 10;
        double before = 0, fastest = 0;
        const Played played = play(60, 100, [&, ms = 0]() mutable {
            if (ms > 0 || motor.outMm() >= 60) ++ms;
            if (ms > 0) {
                settings.speed = 3;
                settings.stroke = stroke;
            }
            fastest = std::max(fastest, before - motor.outMm());
            before = motor.outMm();
            return ms < 1500;
        });
        TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.03, fastest);
        TEST_ASSERT_DOUBLE_WITHIN(8, 60, played.mostMm);
        TEST_ASSERT_FALSE(motor.softer);
    }
}

// The force limit can end a stroke at any moment, also with new settings: the
// carriage goes back, and only then out again.
void test_force_limit_always_takes_the_carriage_back() {
    for (const bool holds : {false, true}) {
        for (int at = 2; at < 20; ++at) {
            setUp();
            waits = holds;
            double most = 0, least = 80;
            const Played played = play(50, 100, [&, ms = 0]() mutable {
                if (ms > 0 || motor.outMm() >= 80) ++ms;
                if (ms > 0 && ms < at) settings.stroke = 30;
                pressed |= ms == at;
                if (ms > 0 && ms <= at + 200) {
                    most = std::max(most, motor.outMm());
                    least = std::min(least, motor.outMm());
                }
                return ms < 1000;
            });
            // 80 mm back take 160 ms.
            TEST_ASSERT_DOUBLE_WITHIN(1, 80, most);
            TEST_ASSERT_DOUBLE_WITHIN(1, 0, least);
            TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm, played.mostMm);
            TEST_ASSERT_DOUBLE_WITHIN(0.1, 0, played.leastMm);
        }
    }
}

void test_stroke_goes_on_once_the_stop_has_ended() {
    motor.stopMs = 500;
    const Played played = play(5, 100, [&, ms = 0]() mutable {
        if (ms > 0 || motor.outMm() >= 30) ++ms;
        if (ms > 0 && ms < 50) settings.speed = 0;
        return ms < 5000;
    });
    TEST_ASSERT_FALSE(motor.cut);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, railMm, played.mostMm);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_session_plays_the_stroke_that_is_set);
    RUN_TEST(test_next_session_plays_its_own_stroke);
    RUN_TEST(test_next_session_begins_at_the_start_of_the_stroke);
    RUN_TEST(test_next_session_goes_at_its_own_speed_from_the_first_move);
    RUN_TEST(test_smaller_stroke_ends_the_stroke_on_its_way);
    RUN_TEST(test_smaller_stroke_counts_after_a_pause);
    RUN_TEST(test_larger_stroke_counts_from_the_next_one);
    RUN_TEST(test_shorter_stroke_keeps_its_brake);
    RUN_TEST(test_way_back_begins_at_the_speed_that_is_set);
    RUN_TEST(test_force_limit_always_takes_the_carriage_back);
    RUN_TEST(test_stroke_goes_on_once_the_stop_has_ended);
    return UNITY_END();
}
