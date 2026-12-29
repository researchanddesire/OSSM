// The real homing code on a simulated OSSM (rail.h): a home finds both stops
// gently from wherever it starts, and one that fails leaves the motor free.

#include "board.h"

#include <random>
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

constexpr double weak = 4.07;  // percent, of a stop that barely shows
constexpr double weakStrokeMm = 163.1;  // between two of them

double mm(float steps) { return steps / Config::Driver::stepsPerMM; }

void startHome() {
    ossm.fastestArrivalMmS = ossm.longestPressMs = 0;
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
// up to two millimetres, or three with stops that barely show.
void expectHomed(double strokeMm = 161.8) {
    TEST_ASSERT_EQUAL_STRING_MESSAGE("menu", rail::state.c_str(), errorState.message.c_str());
    TEST_ASSERT_TRUE(calibration.isHomed);
    TEST_ASSERT_DOUBLE_WITHIN(1.0, strokeMm, mm(calibration.measuredStrokeSteps));
    TEST_ASSERT_DOUBLE_WITHIN(1.0, ossm.home.atMm - 9.5, ossm.carriageMm);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(27, ossm.fastestArrivalMmS);  // the seek's 25 mm/s
}

// Both ends of the stroke lie on this side of their stops, with room to spare.
// With a reading that gets over the limit by chance, the second touch may still
// take a stop for a belt that skips.
void expectStrokeOnRail() {
    TEST_ASSERT_TRUE_MESSAGE(rail::state != "error", errorState.message.c_str());
    const double homeMm = ossm.targetMm - mm(stepper->getCurrentPosition());
    TEST_ASSERT_GREATER_THAN_DOUBLE(5, ossm.home.atMm - homeMm);
    TEST_ASSERT_GREATER_THAN_DOUBLE(5, homeMm - mm(calibration.measuredStrokeSteps) - ossm.far.atMm);
    TEST_ASSERT_GREATER_THAN_DOUBLE(155, mm(calibration.measuredStrokeSteps));
}

// Somebody stops the home. Nothing moves after that.
void stopHome() {
    cancelMotorHomingSession();
    rail::state = "menu";
}

void expectError(const char *text) {
    TEST_ASSERT_EQUAL_STRING("error", rail::state.c_str());
    TEST_ASSERT_EQUAL_STRING(text, errorState.message.c_str());
    TEST_ASSERT_FALSE(calibration.isHomed);
}

void expectNoStopFound() {
    expectError(motor_safety_text::forHoming(motor_safety_text::Homing::NoStopFound));
}

// The carriage stands there and the servo wants nothing else.
void expectFreeAt(double at) {
    TEST_ASSERT_DOUBLE_WITHIN(0.1, at, ossm.carriageMm);
    TEST_ASSERT_DOUBLE_WITHIN(0.001, 0, ossm.pressMm());
}

// A home that has met a stop too weak to see and is on its way back from it.
void startWayBack() {
    ossm.far = {ossm.far.atMm, 2.0, 1.0};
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
    rail::forgetWeakStops();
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

// The homing task runs above Bluetooth and Wi-Fi on the same core, and every
// conversion keeps them waiting. With 16 a millisecond the core's idle task did
// not run for 5 s, and the watchdog said so (Test Rig, 2026-12-23).
// Until then a dip in the supply is part of switching the OSSM on.
void test_a_home_says_when_the_rod_may_move() {
    for (const bool hat : {false, true}) {
        ossm = {};
        ossm.hat = hat;
        goHome();
        expectHomed();
        TEST_ASSERT_TRUE_MESSAGE(ossm.stoodUntilThen, hat ? "with a HAT" : "without");
    }
}

void test_a_home_leaves_time_for_bluetooth() {
    for (const bool hat : {false, true}) {
        ossm.hat = hat;
        ossm.sensorReads = 0;
        const double began = rail::nowMs();
        goHome();
        expectHomed();
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(2.1, ossm.sensorReads / (rail::nowMs() - began));
    }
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

// Without a HAT that press is part of the level that the board measures at
// rest, and no stop stands out from it.
void test_a_home_without_a_hat_of_a_motor_that_presses_from_the_start() {
    ossm.windUpMs = 200;
    for (const double pressMm : {0.2, 1.0, 3.0, 20.0}) {
        ossm.carriageMm = ossm.home.atMm;
        ossm.targetMm = ossm.home.atMm + pressMm;
        waitMs(1000);
        goHome();
        expectHomed();
    }
}

// The first pass goes further into this stop, so nothing shows the press.
void test_a_motor_that_presses_on_the_far_stop_has_to_be_switched_off() {
    ossm.carriageMm = ossm.far.atMm;
    ossm.targetMm = ossm.far.atMm - 5;
    goHome();
    expectNoStopFound();
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 5, ossm.pressMm());  // no harder than before
    ossm.motorPowered = false;
    waitMs(1000);
    ossm.motorPowered = true;
    goHome();
    expectHomed();
}

// ------------------------------------------------- after a home that was stopped

// The stop comes while the carriage touches an end stop, and the motor presses
// on it until the next home.
void test_a_home_after_one_that_was_stopped_on_an_end_stop() {
    ossm.windUpMs = 200;
    for (const bool far : {true, false}) {
        startHome();
        waitFor([far] { return ossm.pressMm() > 0 && (ossm.targetMm < -100) == far; }, "no touch");
        stopHome();
        waitMs(5000);
        TEST_ASSERT_GREATER_THAN_DOUBLE(0, ossm.pressMm());
        goHome();
        expectHomed();
    }
}

// The home began with the motor pressing, and the stop comes about when the
// carriage gets free.
void test_a_home_after_one_that_was_stopped_while_the_motor_got_free() {
    ossm.windUpMs = 200;
    for (int ms = 1000; ms <= 2000; ms += 50) {
        ossm.carriageMm = ossm.home.atMm;
        ossm.targetMm = ossm.home.atMm + 10;
        waitMs(1000);
        startHome();
        waitMs(ms);
        stopHome();
        waitMs(500);
        goHome();
        expectHomed();
    }
}

// Since the stop the motor lost its supply and somebody pushed the rod in or
// out. The next home goes back a little first and meets an end stop there.
void test_a_home_after_one_that_was_stopped_and_a_rod_moved_since() {
    ossm.windUpMs = 200;
    for (const bool out : {false, true}) {
        startHome();
        // On its way out in the first pass, in again in the second.
        waitFor([out] { return out ? ossm.targetMm > 5 : ossm.targetMm < -50; }, "no way");
        stopHome();
        ossm.motorPowered = false;
        ossm.carriageMm = (out ? ossm.far : ossm.home).atMm;
        waitMs(1000);
        ossm.motorPowered = true;
        goHome();
        expectHomed();
    }
}

// ------------------------------------------------- a pass without a stop

// The stops raise the current, but by too little (2 percent of 6).
void test_a_first_pass_without_a_stop_leaves_the_motor_free() {
    ossm.far.boardPercent = 2;
    goHome();
    expectNoStopFound();
    expectFreeAt(0);
}

void test_a_second_pass_without_a_stop_leaves_the_motor_free() {
    ossm.home.boardPercent = 2;
    goHome();
    expectNoStopFound();
    expectFreeAt(0);
}

void test_a_pass_without_a_stop_leaves_the_motor_free_with_a_hat() {
    ossm.hat = true;
    ossm.far = {ossm.far.atMm, 4.0, 1.0};
    goHome();
    expectNoStopFound();
    expectFreeAt(0);
}

// It doesn't go back to where the motor pressed at the start.
void test_the_way_back_ends_where_the_motor_got_free() {
    ossm.windUpMs = 200;
    ossm.carriageMm = ossm.home.atMm;
    ossm.targetMm = ossm.home.atMm + 10;
    ossm.far.boardPercent = 2;
    waitMs(1000);
    goHome();
    expectNoStopFound();
    TEST_ASSERT_DOUBLE_WITHIN(0.001, 0, ossm.pressMm());
    TEST_ASSERT_LESS_THAN_DOUBLE(ossm.home.atMm, ossm.carriageMm);
}

// The pass takes a rough spot for a stop again and again, and its time runs
// out on the way.
void test_a_pass_that_takes_too_long_goes_back() {
    ossm.roughEveryMm = 8;
    goHome();
    expectError(ui::strings::homingTookTooLong);
    expectFreeAt(0);
}

// ------------------------------------------------- a stop that barely shows

// The machine of rad-app#3716: its stops raise the current by 4.07 percent,
// where a stop counts from 6. The first home after a start looks for one the
// whole way, and only then again at the push that it felt. From then on that
// push is enough, on the other stop and in every home.
void test_a_home_finds_stops_that_barely_show() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    goHome();
    expectHomed(weakStrokeMm);
    TEST_ASSERT_GREATER_THAN_DOUBLE(10000, ossm.longestPressMs);
    goHome();
    expectHomed(weakStrokeMm);
    TEST_ASSERT_LESS_THAN_DOUBLE(1000, ossm.longestPressMs);
}

void test_a_home_finds_one_stop_that_barely_shows() {
    for (const bool far : {true, false}) {
        rail::forgetWeakStops();
        ossm.far.boardPercent = far ? weak : 40;
        ossm.home.boardPercent = far ? 40 : weak;
        goHome();
        expectHomed((161.8 + weakStrokeMm) / 2);
    }
}

// A machine with normal stops homes as before, stiff rail or not.
void test_stops_that_show_get_no_second_look() {
    for (const double percent : {0.0, 5.0}) {
        ossm.stiff = {-60, -30, percent};
        const double began = rail::nowMs();
        goHome();
        expectHomed();
        TEST_ASSERT_LESS_THAN_DOUBLE(300, ossm.longestPressMs);
        TEST_ASSERT_LESS_THAN_DOUBLE(25000, rail::nowMs() - began);
    }
}

// Shorter than 10 mm, such a stretch is not taken for a stop, in the first home
// or later.
void test_a_weak_stop_is_told_from_a_stiff_spot() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    ossm.stiff = {-68, -60, 4.5};
    goHome();
    expectHomed(weakStrokeMm);
    goHome();
    expectHomed(weakStrokeMm);
}

// A longer one can be. The stroke then ends there, on this side of the stop.
void test_a_long_stiff_stretch_only_makes_the_stroke_shorter() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    ossm.stiff = {-130, -100, 4.5};
    goHome();
    expectHomed(89.1);
}

// The carriage arrives with a knock over the limit and then pushes weakly, so
// the slow second touch finds nothing.
void test_a_weak_stop_that_first_shows_with_a_knock() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    ossm.windUpMs = 20;
    ossm.far.shows = ossm.home.shows = [](double pressingMs) {
        const bool fast = stepper->getSpeedInMilliHz() / 1000.0 > 10 * Config::Driver::stepsPerMM;
        return fast && pressingMs < 40 ? 2.0 : 1.0;
    };
    goHome();
    expectHomed();
}

// A 57AIM30 gives up half of its current after it has pressed for some seconds.
// One that lets go altogether, time and again, looks like a belt that skips.
// The command is far behind the stop by then.
void test_a_weak_stop_of_a_servo_that_lets_go() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    for (const double left : {0.5, 0.05}) {
        rail::forgetWeakStops();
        ossm.far.shows = ossm.home.shows = [left](double pressingMs) {
            return std::fmod(pressingMs, 4000) < 2000 ? 1.0 : left;
        };
        goHome();
        expectHomed(weakStrokeMm);
    }
}

// A stop that shows only after a while. The place where it showed lies behind
// it, and a home there would end the strokes in the stop.
void test_a_stop_that_shows_late_is_not_taken() {
    for (const bool far : {true, false}) {
        rail::forgetWeakStops();
        (far ? ossm.far : ossm.home).boardPercent = weak;
        (far ? ossm.far : ossm.home).shows = [](double pressingMs) {
            return pressingMs < 3000 ? 0.5 : 1.0;
        };
        goHome();
        expectNoStopFound();
        expectFreeAt(0);
        ossm.far.boardPercent = 40;
        ossm.far.shows = nullptr;
    }
}

// These stops raise the reading to about the limit of 6 percent, so it gets
// over that by chance, or only once the motor has pressed for a while. The
// command is far behind the stop by then. A home from there would make the
// stroke longer than the rail, and later strokes would run into the stop.
void test_a_stop_that_counts_late_is_where_the_push_began() {
    std::mt19937 noise(1);
    for (const double percent : {5.3, 5.5}) {
        for (int home = 0; home < 8; ++home) {
            rail::forgetWeakStops();
            ossm.far.boardPercent = ossm.home.boardPercent = percent;
            ossm.far.shows = ossm.home.shows = [&noise, percent](double) {
                return 1 + std::normal_distribution<double>(0, 0.6 / percent)(noise);
            };
            goHome();
            expectStrokeOnRail();
        }
    }
    for (const double percent : {6.5, 8.0}) {
        for (const double after : {300, 1000, 2000, 4000}) {
            rail::forgetWeakStops();
            ossm.far.boardPercent = ossm.home.boardPercent = percent;
            ossm.far.shows = ossm.home.shows = [percent, after](double pressingMs) {
                return pressingMs < after ? 5.5 / percent : 1.0;
            };
            goHome();
            expectHomed(162.6);
        }
    }
}

// These show more and more while the motor presses, so every limit is reached
// after a while, wherever the command stands by then.
void test_a_stop_that_shows_more_and_more_is_where_the_push_began() {
    for (const double percent : {4.0, 4.5, 5.0, 5.5}) {
        for (const double perSecond : {0.5, 1.1, 1.25, 1.35, 2.0, 4.0}) {
            rail::forgetWeakStops();
            ossm.far.boardPercent = ossm.home.boardPercent = 1;
            ossm.far.shows = ossm.home.shows = [percent, perSecond](double pressingMs) {
                return percent + perSecond * pressingMs / 1000;
            };
            goHome();
            expectStrokeOnRail();
        }
    }
}

// The second touch goes at half the speed. Where the first one went on for long it
// would press on the stop for longer still, so it has 20 s, and the look at the
// push decides then. The way back takes the servo's target off the stop.
void test_a_second_touch_does_not_press_for_long() {
    double pressedMs = 0;
    bool first = true;
    ossm.far.boardPercent = ossm.home.boardPercent = 5;
    ossm.far.shows = [&](double pressingMs) {
        if (pressingMs < pressedMs) first = false;
        pressedMs = pressingMs;
        return first && pressingMs > 11000 ? 1.6 : 1.0;
    };
    goHome();
    expectHomed(162.8);
    TEST_ASSERT_FALSE(first);
    TEST_ASSERT_LESS_THAN_DOUBLE(23000, ossm.longestPressMs);
}

// A servo that lets go for a moment after some seconds, again and again, looks like
// a belt that skips.
void test_a_weak_stop_is_told_from_a_belt_that_skips() {
    ossm.far.boardPercent = ossm.home.boardPercent = 5.5;
    for (const double every : {240, 260, 270, 280, 300, 350}) {
        rail::forgetWeakStops();
        ossm.far.shows = ossm.home.shows = [every](double pressingMs) {
            return pressingMs < 2000 || std::fmod(pressingMs, every) > 60 ? 1.0 : 0.05;
        };
        goHome();
        expectHomed(162.6);
    }
}

// Here the push itself showed only after a second. Nothing tells then how far
// the command is behind the stop.
void test_a_stop_that_shows_nothing_at_first_is_not_taken() {
    ossm.far.shows = [](double pressingMs) { return pressingMs < 1000 ? 0.05 : 0.2; };
    goHome();
    expectNoStopFound();
    expectFreeAt(0);
}

// The rail runs stiffly in front of a normal stop, and the servo goes on holding
// the carriage there. That is no reason to look for the stop anywhere else.
void test_a_stop_behind_a_stiff_stretch_is_found_where_it_is() {
    for (const double fromMm : {ossm.far.atMm, -30.0}) {
        ossm.stiff = {fromMm, fromMm + 38.4, 5.0, 4.0};
        const double began = rail::nowMs();
        goHome();
        expectHomed();
        TEST_ASSERT_LESS_THAN_DOUBLE(20000, rail::nowMs() - began);
    }
}

// One that shows hardly more than the 6 percent could just as well be a stiffer
// place. The stroke then ends where the stiff stretch begins.
void test_a_stop_that_only_just_shows_behind_a_stiff_stretch_makes_the_stroke_shorter() {
    for (const double percent : {6.5, 7.0, 7.4}) {
        rail::forgetWeakStops();
        ossm.far.boardPercent = ossm.home.boardPercent = percent;
        ossm.stiff = {ossm.far.atMm, ossm.far.atMm + 38.4, 5.0, 4.0};
        goHome();
        expectHomed(123.8);
    }
}

// The carriage touches the stop when the home begins, so it can't go back
// further than that.
void test_a_home_that_starts_on_a_weak_stop() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    for (const double at : {ossm.far.atMm, ossm.far.atMm + 4, ossm.home.atMm}) {
        rail::forgetWeakStops();
        ossm.carriageMm = ossm.targetMm = at;
        goHome();
        expectHomed(weakStrokeMm);
    }
}

// Somebody stops the home while it presses, goes back, stands or looks again.
// Nothing moves then, and the next home finds its stops. That one goes back far
// enough first, because a servo presses on for as long as its target is behind
// the stop.
void test_a_home_after_one_that_was_stopped_on_a_weak_stop() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    ossm.windUpMs = 200;
    // The seek begins after 1 s, meets the stop after 8 and ends after 21. The
    // way back takes 3.4 s. The second look begins 1.2 s later and is on the
    // stop after 2 more.
    for (const uint32_t after : {8100, 16000, 23000, 25000, 27750}) {
        for (const bool powerCut : {false, true}) {
            rail::forgetWeakStops();
            ossm.carriageMm = ossm.targetMm = 0;
            startHome();
            waitMs(after);
            TEST_ASSERT_EQUAL_STRING("homing", rail::state.c_str());
            stopHome();
            waitMs(100);
            const double target = ossm.targetMm;
            waitMs(1000);
            TEST_ASSERT_EQUAL_DOUBLE(target, ossm.targetMm);
            if (powerCut) {
                ossm.motorPowered = false;
                waitMs(100);
                ossm.motorPowered = true;
            }
            goHome();
            expectHomed(162.8);
        }
    }
}

// The next home goes back first, and somebody stops that one as well. The third
// one still knows how far to go.
void test_a_home_after_two_that_were_stopped_on_a_weak_stop() {
    ossm.far.boardPercent = ossm.home.boardPercent = weak;
    // The motor presses since 8 s; the way back begins after 1 s and takes up to 7.
    for (const uint32_t after : {500, 1500, 3000, 6000, 8500}) {
        rail::forgetWeakStops();
        ossm.carriageMm = ossm.targetMm = 0;
        startHome();
        waitMs(16000);
        stopHome();
        waitMs(500);
        startHome();
        waitMs(after);
        TEST_ASSERT_EQUAL_STRING("homing", rail::state.c_str());
        stopHome();
        waitMs(500);
        goHome();
        expectHomed(weakStrokeMm);
    }
}

// Somebody stops the home while it looks at a stop that counted late.
void test_a_home_after_one_that_was_stopped_on_a_late_stop() {
    for (const uint32_t after : {9900, 10100, 10300, 10600, 11000, 11500, 12500, 14000}) {
        rail::forgetWeakStops();
        ossm.carriageMm = ossm.targetMm = 0;
        ossm.far.boardPercent = 6.5;
        ossm.far.shows = [](double pressingMs) { return pressingMs < 2000 ? 0.85 : 1.0; };
        startHome();
        waitMs(after);
        TEST_ASSERT_EQUAL_STRING("homing", rail::state.c_str());
        stopHome();
        waitMs(500);
        goHome();
        expectHomed(162.2);
    }
}

// ------------------------------------------------- the way back ends early

void test_a_stop_ends_the_way_back() {
    startWayBack();
    const double at = ossm.carriageMm;
    stopHome();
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
        RUN_TEST(test_a_home_says_when_the_rod_may_move);
    RUN_TEST(test_a_home_leaves_time_for_bluetooth);
        RUN_TEST(test_a_home_finds_both_stops_on_a_shared_bus);
        RUN_TEST(test_a_home_starts_anywhere_on_the_rail);
        RUN_TEST(test_a_home_after_the_motor_lost_its_supply_in_a_stroke);
        RUN_TEST(test_a_home_after_somebody_moved_the_rod);
        RUN_TEST(test_a_home_of_a_motor_that_presses_from_the_start);
        RUN_TEST(test_a_home_without_a_hat_of_a_motor_that_presses_from_the_start);
        RUN_TEST(test_a_motor_that_presses_on_the_far_stop_has_to_be_switched_off);
        RUN_TEST(test_a_home_after_one_that_was_stopped_on_an_end_stop);
        RUN_TEST(test_a_home_after_one_that_was_stopped_while_the_motor_got_free);
        RUN_TEST(test_a_home_after_one_that_was_stopped_and_a_rod_moved_since);
        RUN_TEST(test_a_first_pass_without_a_stop_leaves_the_motor_free);
        RUN_TEST(test_a_second_pass_without_a_stop_leaves_the_motor_free);
        RUN_TEST(test_a_pass_without_a_stop_leaves_the_motor_free_with_a_hat);
        RUN_TEST(test_the_way_back_ends_where_the_motor_got_free);
        RUN_TEST(test_a_pass_that_takes_too_long_goes_back);
        RUN_TEST(test_a_home_finds_stops_that_barely_show);
        RUN_TEST(test_a_home_finds_one_stop_that_barely_shows);
        RUN_TEST(test_stops_that_show_get_no_second_look);
        RUN_TEST(test_a_weak_stop_is_told_from_a_stiff_spot);
        RUN_TEST(test_a_long_stiff_stretch_only_makes_the_stroke_shorter);
        RUN_TEST(test_a_weak_stop_that_first_shows_with_a_knock);
        RUN_TEST(test_a_weak_stop_of_a_servo_that_lets_go);
        RUN_TEST(test_a_stop_that_shows_late_is_not_taken);
        RUN_TEST(test_a_stop_that_counts_late_is_where_the_push_began);
        RUN_TEST(test_a_stop_that_shows_more_and_more_is_where_the_push_began);
        RUN_TEST(test_a_second_touch_does_not_press_for_long);
        RUN_TEST(test_a_weak_stop_is_told_from_a_belt_that_skips);
        RUN_TEST(test_a_stop_that_shows_nothing_at_first_is_not_taken);
        RUN_TEST(test_a_stop_behind_a_stiff_stretch_is_found_where_it_is);
        RUN_TEST(test_a_stop_that_only_just_shows_behind_a_stiff_stretch_makes_the_stroke_shorter);
        RUN_TEST(test_a_home_that_starts_on_a_weak_stop);
        RUN_TEST(test_a_home_after_one_that_was_stopped_on_a_weak_stop);
        RUN_TEST(test_a_home_after_two_that_were_stopped_on_a_weak_stop);
        RUN_TEST(test_a_home_after_one_that_was_stopped_on_a_late_stop);
        RUN_TEST(test_a_stop_ends_the_way_back);
        RUN_TEST(test_an_alarm_ends_the_way_back);
        RUN_TEST(test_a_silent_servo_ends_the_way_back);
        failures = UNITY_END();
    });
    return failures;
}
