// The real homing code on a simulated OSSM (rail.h): a home finds both stops
// gently from wherever it starts, and one that fails leaves the motor free.

#include "board.h"

#include <unity.h>

#include "Strings.h"
#include "constants/Config.h"
#include "motor_safety_text.h"
#include "ossm/homing/homing.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "rail.h"
#include "services/motorSafety.h"

using rail::ossm;
using rail::waitMs;

namespace {

double mm(float steps) { return steps / Config::Driver::stepsPerMM; }

void startHome() {
    ossm.fastestArrivalMmS = 0;
    rail::state = "homing";
    homing::startHoming();
}

// Waits until the home is over, or `seen` is true.
template <class Seen>
void waitFor(Seen seen, const char *what) {
    for (int ms = 0; ms < 200000; ++ms) {
        if (seen()) return;
        waitMs(1);
    }
    TEST_FAIL_MESSAGE(what);
}
void goHome() {
    startHome();
    waitFor([] { return rail::state != "homing"; }, "the home never ended");
    waitMs(50);
}

// 180.8 mm between the stops, less 10 mm off each. Where a stop was seen adds
// up to two millimetres.
void expectHomed() {
    TEST_ASSERT_EQUAL_STRING_MESSAGE("menu", rail::state.c_str(), errorState.message.c_str());
    TEST_ASSERT_TRUE(calibration.isHomed);
    TEST_ASSERT_DOUBLE_WITHIN(1.0, 161.8, mm(calibration.measuredStrokeSteps));
    TEST_ASSERT_DOUBLE_WITHIN(1.0, ossm.home.atMm - 9.5, ossm.carriageMm);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(27, ossm.fastestArrivalMmS);  // the seek's 25 mm/s
}

void expectError(const char *text) {
    TEST_ASSERT_EQUAL_STRING("error", rail::state.c_str());
    TEST_ASSERT_EQUAL_STRING(text, errorState.message.c_str());
    TEST_ASSERT_FALSE(calibration.isHomed);
}

// The carriage stands there and the servo wants nothing else.
void expectFreeAt(double at) {
    TEST_ASSERT_DOUBLE_WITHIN(0.1, at, ossm.carriageMm);
    TEST_ASSERT_DOUBLE_WITHIN(0.001, 0, ossm.pressMm());
}

// A home that has met a stop too weak to see and is on its way back from it.
void startWayBack() {
    ossm.far = {ossm.far.atMm, 4.0, 1.0};
    startHome();
    waitFor([] { return ossm.pressMm() > 0; }, "the carriage never met the stop");
    waitFor([] { return ossm.pressMm() == 0; }, "there is no way back");
    waitMs(300);
    TEST_ASSERT_EQUAL_STRING("homing", rail::state.c_str());
}

}  // namespace

// Like after a start: the count is 0 where the carriage stands.
void setUp() {
    cancelMotorHomingSession();
    ossm = rail::Ossm{};
    if (getMotorSafetyStatus().latched) {
        ossm.hat = true;
        waitMs(1000);
        TEST_ASSERT_TRUE(resetMotorSafetyAfterReview());
        ossm.hat = false;
    }
    waitMs(100);
    stepper->forceStopAndNewPosition(0);
    calibration = CalibrationState{};
    errorState.set("");
    rail::state = "menu";
}
void tearDown() {}

// ------------------------------------------------- a home

void test_a_home_finds_both_stops() {
    goHome();
    expectHomed();
    goHome();
    expectHomed();
}

void test_a_home_finds_both_stops_with_a_hat() {
    ossm.hat = true;
    goHome();
    expectHomed();
}

// Next to another master on the servo's bus each stop is touched once.
void test_a_home_finds_both_stops_on_a_shared_bus() {
    ossm.hat = ossm.sharedBus = true;
    goHome();
    expectHomed();
}

void test_a_home_starts_anywhere_on_the_rail() {
    ossm.carriageMm = ossm.targetMm = -100;
    goHome();
    expectHomed();
}

// ------------------------------------------------- the count at the start

// The motor loses its supply in the middle of a stroke and the board runs on:
// the count goes to the end of the stroke, the carriage does not.
void test_a_home_after_the_motor_lost_its_supply_in_a_stroke() {
    goHome();
    stepper->setSpeedInHz(2000);
    stepper->moveTo(-120 * 20);
    waitFor([] { return ossm.carriageMm < -50; }, "no stroke");
    ossm.motorPowered = false;
    waitFor([] { return !stepper->isRunning(); }, "the stroke never ended");
    ossm.motorPowered = true;
    TEST_ASSERT_LESS_THAN_DOUBLE(-60, mm(stepper->getCurrentPosition()) - ossm.carriageMm);
    goHome();
    expectHomed();
}

// The rod is pulled out while the motor has no supply.
void test_a_home_after_somebody_moved_the_rod() {
    goHome();
    stepper->moveTo(-120 * 20);
    waitFor([] { return !stepper->isRunning(); }, "the stroke never ended");
    ossm.motorPowered = false;
    waitMs(1000);
    ossm.carriageMm = -10;
    waitMs(10);
    ossm.motorPowered = true;
    goHome();
    expectHomed();
}

// The board restarts while the motor keeps its supply and presses on the home
// stop. The count is 0 there, but the carriage can't get to where that is.
void test_a_home_of_a_motor_that_presses_from_the_start() {
    ossm.hat = true;
    ossm.carriageMm = ossm.home.atMm;
    ossm.targetMm = ossm.home.atMm + 20;
    goHome();
    expectHomed();
}

// ------------------------------------------------- a pass without a stop

// The stops raise the current, but by too little (4 percent of 6).
void test_a_first_pass_without_a_stop_leaves_the_motor_free() {
    ossm.far.boardPercent = 4;
    goHome();
    expectError(ui::strings::homingNoContact);
    expectFreeAt(0);
}

void test_a_second_pass_without_a_stop_leaves_the_motor_free() {
    ossm.home.boardPercent = 4;
    goHome();
    expectError(ui::strings::homingNoContact);
    expectFreeAt(0);
}

void test_a_pass_without_a_stop_leaves_the_motor_free_with_a_hat() {
    ossm.hat = true;
    ossm.far = {ossm.far.atMm, 4.0, 1.0};
    goHome();
    expectError(ui::strings::homingNoContact);
    expectFreeAt(0);
}

// The pass takes a rough spot for a stop again and again, and its time runs
// out on the way.
void test_a_pass_that_takes_too_long_goes_back() {
    ossm.roughEveryMm = 8;
    goHome();
    expectError(ui::strings::homingTookTooLong);
    expectFreeAt(0);
}

// ------------------------------------------------- the way back ends early

void test_a_stop_ends_the_way_back() {
    startWayBack();
    const double at = ossm.carriageMm;
    cancelMotorHomingSession();
    rail::state = "menu";
    waitMs(5000);
    TEST_ASSERT_DOUBLE_WITHIN(1.0, at, ossm.carriageMm);
    TEST_ASSERT_EQUAL_STRING("menu", rail::state.c_str());
    TEST_ASSERT_EQUAL_STRING("", errorState.message.c_str());
}

void test_an_alarm_ends_the_way_back() {
    ossm.hat = true;
    startWayBack();
    const double at = ossm.carriageMm;
    ossm.alarm = 0x15;
    waitMs(5000);
    char text[motor_safety_text::alarmTextSize];
    motor_safety_text::forAlarm(0x15, text, sizeof(text));
    expectError(text);
    TEST_ASSERT_DOUBLE_WITHIN(6.0, at, ossm.carriageMm);
}

void test_a_silent_servo_ends_the_way_back() {
    ossm.hat = true;
    startWayBack();
    const double at = ossm.carriageMm;
    ossm.servoAnswers = false;
    waitMs(5000);
    TEST_ASSERT_EQUAL_STRING("error", rail::state.c_str());
    TEST_ASSERT_TRUE(errorState.motorSilent);
    TEST_ASSERT_DOUBLE_WITHIN(30.0, at, ossm.carriageMm);  // 250 ms at 100 mm/s
}

int main(int argc, char **argv) {
    int failures = 0;
    rail::run([&failures] {
        initMotorSafety();
        UNITY_BEGIN();
        RUN_TEST(test_a_home_finds_both_stops);
        RUN_TEST(test_a_home_finds_both_stops_with_a_hat);
        RUN_TEST(test_a_home_finds_both_stops_on_a_shared_bus);
        RUN_TEST(test_a_home_starts_anywhere_on_the_rail);
        RUN_TEST(test_a_home_after_the_motor_lost_its_supply_in_a_stroke);
        RUN_TEST(test_a_home_after_somebody_moved_the_rod);
        RUN_TEST(test_a_home_of_a_motor_that_presses_from_the_start);
        RUN_TEST(test_a_first_pass_without_a_stop_leaves_the_motor_free);
        RUN_TEST(test_a_second_pass_without_a_stop_leaves_the_motor_free);
        RUN_TEST(test_a_pass_without_a_stop_leaves_the_motor_free_with_a_hat);
        RUN_TEST(test_a_pass_that_takes_too_long_goes_back);
        RUN_TEST(test_a_stop_ends_the_way_back);
        RUN_TEST(test_an_alarm_ends_the_way_back);
        RUN_TEST(test_a_silent_servo_ends_the_way_back);
        failures = UNITY_END();
    });
    return failures;
}
