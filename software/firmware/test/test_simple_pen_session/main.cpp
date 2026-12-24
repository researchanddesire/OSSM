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
    }

    int8_t setSpeedInHz(uint32_t speed) override { nextHz_ = speed; return 0; }
    int8_t moveTo(int32_t position, bool) override {
        target_ = position;
        hz_ = nextHz_;
        running_ = true;
        return 0;
    }
    bool isRunning() override { return running_ && target_ != at_; }
    int32_t getCurrentPosition() override { return static_cast<int32_t>(std::lround(at_)); }
    void stopMove() override { running_ = false; }
    void forceStop() override { running_ = false; }

    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return false; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { return true; }
    bool disableOutputs() override { return true; }
    int8_t setAcceleration(int32_t) override { return 0; }
    uint32_t getAcceleration() override { return 0; }
    uint32_t getSpeedInMilliHz() override { return 0; }
    void applySpeedAcceleration() override {}
    int8_t move(int32_t, bool) override { return 0; }
    void setCurrentPosition(int32_t) override {}
    void forceStopAndNewPosition(int32_t) override {}

private:
    double at_ = 0, target_ = 0, hz_ = 0, nextHz_ = 0;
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
inline void vTaskDelay(uint32_t ms) {
    for (; ms > 0 && plays; --ms) {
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

#include "services/forceLimit.h"
namespace forceLimit {
bool takeYield() { return false; }
bool yieldWaits() { return false; }
void endStroke(uint64_t, bool (*)(uint64_t)) {}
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

// `goesOn` is asked every millisecond.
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
    calibration.measuredStrokeSteps = railMm * stepsPerMm;
    setsAtOnce = false;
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

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_session_plays_the_stroke_that_is_set);
    RUN_TEST(test_next_session_plays_its_own_stroke);
    RUN_TEST(test_next_session_begins_at_the_start_of_the_stroke);
    RUN_TEST(test_next_session_goes_at_its_own_speed_from_the_first_move);
    return UNITY_END();
}
