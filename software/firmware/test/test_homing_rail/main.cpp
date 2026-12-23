// The real homing code on a simulated OSSM (rail.h): a home finds both stops
// gently from wherever it starts.

#include "board.h"

#include <unity.h>

#include "Strings.h"
#include "constants/Config.h"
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
        failures = UNITY_END();
    });
    return failures;
}
