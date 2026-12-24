#include <unity.h>

#include "motor_authority_logic.h"

using motor_authority::Authority;
using step_dir_interlock::Fault;
using step_dir_interlock::Observation;

void setUp(void) {}
void tearDown(void) {}

namespace {

constexpr bool enaLow = true;
constexpr bool enaHigh = false;

Observation noHat() { return {}; }

// A HAT that polls its own servo, which reports STEP/DIR control.
Observation ownBus() {
    Observation seen;
    seen.hatDetected = true;
    seen.telemetryFresh = true;
    seen.controlsFresh = true;
    seen.modbusEnable = 0;
    return seen;
}

Observation silent(Observation seen) {
    seen.telemetryFresh = false;
    return seen;
}

Observation serialControl(Observation seen) {
    seen.modbusEnable = 1;
    return seen;
}

Observation sharedBus() {
    auto seen = ownBus();
    seen.receiveOnly = true;
    return seen;
}

Authority running() {
    Authority motor;
    motor.monitorStarted();
    return motor;
}

// Homed and in the menu: nobody uses the motor and ENA is still LOW.
Authority homedInMenu() {
    auto motor = running();
    TEST_ASSERT_TRUE(motor.completeHome(motor.beginHome()));
    return motor;
}

void assertFault(Fault expected, Fault actual) {
    TEST_ASSERT_EQUAL(static_cast<int>(expected), static_cast<int>(actual));
}

}  // namespace

// ── Before and without the monitor ────────────────────────────────────────

void test_nobody_moves_before_the_monitor_runs(void) {
    Authority motor;
    const auto ticket = motor.beginHome();
    TEST_ASSERT_FALSE(motor.mayMove(noHat()));
    TEST_ASSERT_FALSE(motor.mayEnable(noHat(), ticket));
    TEST_ASSERT_FALSE(motor.holds(ticket));
    motor.beginStop();
    motor.finishStop();
    TEST_ASSERT_FALSE(motor.beginPlay(motor.revision(), noHat()));
    motor.monitorStarted();
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), noHat()));
    TEST_ASSERT_TRUE(motor.mayEnable(noHat()));
}

void test_no_review_brings_a_missing_monitor_back(void) {
    Authority motor;
    TEST_ASSERT_FALSE(motor.reset(motor.revision()));
    assertFault(Fault::MonitorNotRunning, motor.fault());

    // The task that shows faults could not start either.
    auto started = running();
    started.trip(Fault::MonitorNotRunning);
    TEST_ASSERT_FALSE(started.reset(started.revision()));
    TEST_ASSERT_FALSE(started.mayMove(noHat()));
}

void test_starting_the_monitor_clears_no_other_fault(void) {
    auto motor = running();
    motor.trip(Fault::TelemetryStale);
    motor.monitorStarted();
    assertFault(Fault::TelemetryStale, motor.fault());
}

// ── Homing ────────────────────────────────────────────────────────────────

void test_a_home_holds_the_motor_until_it_completes(void) {
    auto motor = running();
    const auto ticket = motor.beginHome();
    TEST_ASSERT_TRUE(motor.homing());
    TEST_ASSERT_TRUE(motor.inUse());
    TEST_ASSERT_TRUE(motor.holds(ticket));
    TEST_ASSERT_TRUE(motor.mayEnable(ownBus(), ticket));
    // A mode cannot lower ENA in the middle of it.
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus()));

    const auto revision = motor.revision();
    TEST_ASSERT_TRUE(motor.completeHome(ticket));
    TEST_ASSERT_TRUE(motor.current(revision));
    TEST_ASSERT_FALSE(motor.inUse());
    TEST_ASSERT_FALSE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.completeHome(ticket));
}

void test_a_stop_ends_the_home_at_once(void) {
    auto motor = running();
    const auto ticket = motor.beginHome();
    const auto revision = motor.revision();
    TEST_ASSERT_TRUE(motor.beginStop());
    TEST_ASSERT_FALSE(motor.current(revision));
    TEST_ASSERT_FALSE(motor.homing());
    TEST_ASSERT_FALSE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus(), ticket));
    motor.finishStop();
    TEST_ASSERT_FALSE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.completeHome(ticket));
}

void test_nothing_is_enabled_while_a_stop_flushes_the_pulses(void) {
    auto motor = running();
    motor.beginStop();
    // Asked for again before the first stop is through.
    const auto ticket = motor.beginHome();
    TEST_ASSERT_TRUE(motor.stopping());
    TEST_ASSERT_TRUE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus(), ticket));
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus()));
    motor.finishStop();
    TEST_ASSERT_TRUE(motor.mayEnable(ownBus(), ticket));
}

void test_two_stops_at_once_both_have_to_finish(void) {
    auto motor = running();
    motor.beginStop();
    motor.beginStop();
    motor.finishStop();
    TEST_ASSERT_TRUE(motor.stopping());
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus()));
    motor.finishStop();
    TEST_ASSERT_TRUE(motor.mayEnable(ownBus()));
}

void test_a_newer_home_takes_over_from_an_older_one(void) {
    auto motor = running();
    const auto older = motor.beginHome();
    const auto newer = motor.beginHome();
    TEST_ASSERT_FALSE(motor.holds(older));
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus(), older));
    TEST_ASSERT_FALSE(motor.completeHome(older));
    TEST_ASSERT_TRUE(motor.holds(newer));
}

// ── Play ──────────────────────────────────────────────────────────────────

void test_a_mode_uses_the_motor_until_the_next_stop(void) {
    auto motor = homedInMenu();
    TEST_ASSERT_FALSE(motor.inUse());
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
    TEST_ASSERT_TRUE(motor.inUse());
    TEST_ASSERT_TRUE(motor.mayEnable(ownBus()));
    TEST_ASSERT_FALSE(motor.beginStop());  // no home was lost with it
    motor.finishStop();
    TEST_ASSERT_FALSE(motor.inUse());
}

void test_a_mode_that_was_stopped_before_it_began_never_begins(void) {
    auto motor = homedInMenu();
    const auto asked = motor.revision();
    motor.beginStop();
    motor.finishStop();
    TEST_ASSERT_FALSE(motor.beginPlay(asked, ownBus()));
    TEST_ASSERT_FALSE(motor.inUse());
}

void test_a_home_ends_a_mode(void) {
    auto motor = homedInMenu();
    const auto play = motor.revision();
    TEST_ASSERT_TRUE(motor.beginPlay(play, ownBus()));
    const auto ticket = motor.beginHome();
    TEST_ASSERT_FALSE(motor.current(play));
    TEST_ASSERT_TRUE(motor.completeHome(ticket));
    TEST_ASSERT_FALSE(motor.inUse());
}

void test_a_mode_begins_only_with_a_servo_that_may_move(void) {
    auto motor = homedInMenu();
    TEST_ASSERT_FALSE(motor.beginPlay(motor.revision(), silent(ownBus())));
    TEST_ASSERT_FALSE(motor.beginPlay(motor.revision(), serialControl(ownBus())));
    Observation missing;
    missing.hatRequired = true;
    TEST_ASSERT_FALSE(motor.beginPlay(motor.revision(), missing));
    TEST_ASSERT_FALSE(motor.inUse());
    // Nothing is latched by a refusal: it begins once the servo answers.
    assertFault(Fault::None, motor.fault());
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
}

// ── Faults ────────────────────────────────────────────────────────────────

void test_a_hat_that_goes_silent_stops_the_mode(void) {
    auto motor = homedInMenu();
    const auto play = motor.revision();
    TEST_ASSERT_TRUE(motor.beginPlay(play, ownBus()));
    assertFault(Fault::None, motor.watch(ownBus(), enaLow));
    assertFault(Fault::TelemetryStale, motor.watch(silent(ownBus()), enaLow));
    // Announced once, latched for good, also once the servo answers again.
    assertFault(Fault::None, motor.watch(ownBus(), enaHigh));
    assertFault(Fault::TelemetryStale, motor.fault());
    TEST_ASSERT_FALSE(motor.mayMove(ownBus()));
    TEST_ASSERT_FALSE(motor.beginPlay(motor.revision(), ownBus()));
    // The mode's revision still counts, so that its page can show the fault.
    TEST_ASSERT_TRUE(motor.current(play));
}

void test_a_servo_taken_over_by_serial_control_stops_the_mode(void) {
    auto motor = homedInMenu();
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
    assertFault(Fault::DriveNotStepDir, motor.watch(serialControl(ownBus()), enaLow));
    TEST_ASSERT_FALSE(motor.mayMove(ownBus()));
}

void test_a_hat_that_goes_silent_ends_the_home(void) {
    auto motor = running();
    const auto ticket = motor.beginHome();
    const auto revision = motor.revision();
    assertFault(Fault::TelemetryStale, motor.watch(silent(ownBus()), enaLow));
    TEST_ASSERT_FALSE(motor.homing());
    TEST_ASSERT_FALSE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.current(revision));
}

void test_a_motor_switched_off_in_the_menu_is_no_fault(void) {
    auto motor = homedInMenu();
    assertFault(Fault::None, motor.watch(silent(ownBus()), enaLow));
    assertFault(Fault::None, motor.fault());
    TEST_ASSERT_FALSE(motor.mayMove(silent(ownBus())));
    TEST_ASSERT_TRUE(motor.mayMove(ownBus()));
}

void test_after_a_stop_the_menu_rule_applies_again(void) {
    auto motor = homedInMenu();
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
    motor.beginStop();
    motor.finishStop();
    assertFault(Fault::None, motor.watch(silent(ownBus()), enaLow));
}

void test_another_master_stops_an_enabled_motor_in_the_menu_too(void) {
    auto motor = homedInMenu();
    assertFault(Fault::DriveNotStepDir, motor.watch(serialControl(sharedBus()), enaLow));

    auto quiet = homedInMenu();
    assertFault(Fault::TelemetryStale, quiet.watch(silent(sharedBus()), enaLow));
}

void test_a_disabled_motor_never_faults(void) {
    auto motor = running();
    motor.beginHome();
    assertFault(Fault::None, motor.watch(silent(sharedBus()), enaHigh));
    assertFault(Fault::None, motor.watch(serialControl(sharedBus()), enaHigh));
    TEST_ASSERT_TRUE(motor.homing());
}

void test_the_first_fault_is_the_one_that_is_kept(void) {
    auto motor = homedInMenu();
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
    assertFault(Fault::TelemetryStale, motor.watch(silent(ownBus()), enaLow));
    assertFault(Fault::None, motor.watch(serialControl(ownBus()), enaLow));
    motor.trip(Fault::DriveNotStepDir);
    assertFault(Fault::TelemetryStale, motor.fault());
}

void test_a_home_asked_for_during_a_fault_is_ended_by_the_next_look(void) {
    auto motor = running();
    motor.trip(Fault::TelemetryStale);
    const auto ticket = motor.beginHome();
    TEST_ASSERT_FALSE(motor.holds(ticket));
    TEST_ASSERT_FALSE(motor.mayEnable(ownBus(), ticket));
    motor.watch(ownBus(), enaHigh);
    TEST_ASSERT_FALSE(motor.homing());
}

// ── Review ────────────────────────────────────────────────────────────────

void test_a_review_gives_the_motor_back_but_not_to_the_stopped_mode(void) {
    auto motor = homedInMenu();
    const auto play = motor.revision();
    TEST_ASSERT_TRUE(motor.beginPlay(play, ownBus()));
    motor.watch(silent(ownBus()), enaLow);
    TEST_ASSERT_TRUE(motor.reset(motor.revision()));
    assertFault(Fault::None, motor.fault());
    TEST_ASSERT_FALSE(motor.current(play));
    TEST_ASSERT_FALSE(motor.inUse());
    TEST_ASSERT_TRUE(motor.beginPlay(motor.revision(), ownBus()));
}

void test_a_review_of_an_older_stop_clears_nothing(void) {
    auto motor = running();
    motor.trip(Fault::TelemetryStale);
    const auto reviewed = motor.revision();
    motor.beginStop();
    motor.finishStop();
    TEST_ASSERT_FALSE(motor.reset(reviewed));
    assertFault(Fault::TelemetryStale, motor.fault());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_nobody_moves_before_the_monitor_runs);
    RUN_TEST(test_no_review_brings_a_missing_monitor_back);
    RUN_TEST(test_starting_the_monitor_clears_no_other_fault);
    RUN_TEST(test_a_home_holds_the_motor_until_it_completes);
    RUN_TEST(test_a_stop_ends_the_home_at_once);
    RUN_TEST(test_nothing_is_enabled_while_a_stop_flushes_the_pulses);
    RUN_TEST(test_two_stops_at_once_both_have_to_finish);
    RUN_TEST(test_a_newer_home_takes_over_from_an_older_one);
    RUN_TEST(test_a_mode_uses_the_motor_until_the_next_stop);
    RUN_TEST(test_a_mode_that_was_stopped_before_it_began_never_begins);
    RUN_TEST(test_a_home_ends_a_mode);
    RUN_TEST(test_a_mode_begins_only_with_a_servo_that_may_move);
    RUN_TEST(test_a_hat_that_goes_silent_stops_the_mode);
    RUN_TEST(test_a_servo_taken_over_by_serial_control_stops_the_mode);
    RUN_TEST(test_a_hat_that_goes_silent_ends_the_home);
    RUN_TEST(test_a_motor_switched_off_in_the_menu_is_no_fault);
    RUN_TEST(test_after_a_stop_the_menu_rule_applies_again);
    RUN_TEST(test_another_master_stops_an_enabled_motor_in_the_menu_too);
    RUN_TEST(test_a_disabled_motor_never_faults);
    RUN_TEST(test_the_first_fault_is_the_one_that_is_kept);
    RUN_TEST(test_a_home_asked_for_during_a_fault_is_ended_by_the_next_look);
    RUN_TEST(test_a_review_gives_the_motor_back_but_not_to_the_stopped_mode);
    RUN_TEST(test_a_review_of_an_older_stop_clears_nothing);
    return UNITY_END();
}
