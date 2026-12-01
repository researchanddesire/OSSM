#include <unity.h>
#include <initializer_list>
#include "step_dir_interlock.h"

using step_dir_interlock::Fault;
using step_dir_interlock::Observation;
using step_dir_interlock::State;

void setUp(void) {}
void tearDown(void) {}

namespace {

// A HAT that polls its own drive, which reports STEP/DIR control.
Observation ownedStepDir() {
    Observation seen;
    seen.hatDetected = true;
    seen.telemetryFresh = true;
    seen.controlsFresh = true;
    seen.modbusEnable = 0;
    seen.supplyVolts = 24;
    return seen;
}

// The Test Rig arrangement: the PC guard polls the drive and the HAT listens.
Observation guardedStepDir() {
    auto seen = ownedStepDir();
    seen.receiveOnly = true;
    return seen;
}

void assertState(State expected, const Observation &seen) {
    TEST_ASSERT_EQUAL(static_cast<int>(expected),
                      static_cast<int>(step_dir_interlock::evaluate(seen)));
}

bool mayEnable(const Observation &seen) {
    return step_dir_interlock::mayEnable(step_dir_interlock::evaluate(seen));
}

bool mayContinue(const Observation &seen) {
    return step_dir_interlock::mayContinue(step_dir_interlock::evaluate(seen));
}

Fault trip(const Observation &seen) {
    return step_dir_interlock::faultWhileEnabled(step_dir_interlock::evaluate(seen));
}

}  // namespace

// ── No HAT ────────────────────────────────────────────────────────────────

void test_board_without_hat_moves_on_its_own_sensors(void) {
    Observation seen;
    assertState(State::NoHat, seen);
    TEST_ASSERT_TRUE(mayEnable(seen));
    TEST_ASSERT_TRUE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::None), static_cast<int>(trip(seen)));
}

void test_other_master_before_detection_is_still_no_hat(void) {
    auto seen = guardedStepDir();
    seen.hatDetected = false;
    assertState(State::NoHat, seen);
    TEST_ASSERT_TRUE(mayEnable(seen));
}

// ── The HAT owns the bus ──────────────────────────────────────────────────

void test_owned_step_dir_drive_allows_pulses(void) {
    const auto seen = ownedStepDir();
    assertState(State::StepDir, seen);
    TEST_ASSERT_TRUE(mayEnable(seen));
    TEST_ASSERT_TRUE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::None), static_cast<int>(trip(seen)));
}

void test_owned_drive_in_rs485_control_refuses_enable_and_trips(void) {
    auto seen = ownedStepDir();
    seen.modbusEnable = 1;
    assertState(State::DriveInRs485, seen);
    TEST_ASSERT_FALSE(mayEnable(seen));
    TEST_ASSERT_FALSE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::DriveNotStepDir), static_cast<int>(trip(seen)));
}

void test_owned_enable_needs_a_fresh_control_read(void) {
    // Telemetry alone omits register 0 and cannot show the control mode.
    auto seen = ownedStepDir();
    seen.controlsFresh = false;
    assertState(State::HatSilent, seen);
    TEST_ASSERT_FALSE(mayEnable(seen));
}

void test_owned_stale_controls_are_not_trusted_for_their_value(void) {
    auto seen = ownedStepDir();
    seen.controlsFresh = false;
    seen.modbusEnable = 1;
    assertState(State::HatSilent, seen);
}

void test_owned_lost_readings_keep_running_motion_on_board_sensors(void) {
    auto seen = ownedStepDir();
    seen.telemetryFresh = false;
    seen.controlsFresh = false;
    assertState(State::HatSilent, seen);
    TEST_ASSERT_FALSE(mayEnable(seen));
    TEST_ASSERT_TRUE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::None), static_cast<int>(trip(seen)));
}

void test_owned_unread_control_register_refuses_enable(void) {
    auto seen = ownedStepDir();
    seen.modbusEnable = UINT16_MAX;
    TEST_ASSERT_FALSE(mayEnable(seen));
}

// ── The HAT is receive-only (another master shares the bus) ───────────────

void test_guarded_step_dir_drive_allows_pulses(void) {
    const auto seen = guardedStepDir();
    assertState(State::StepDir, seen);
    TEST_ASSERT_TRUE(mayEnable(seen));
    TEST_ASSERT_TRUE(mayContinue(seen));
}

void test_shared_silent_telemetry_stops_pulses(void) {
    auto seen = guardedStepDir();
    seen.telemetryFresh = false;
    assertState(State::MonitorSilent, seen);
    TEST_ASSERT_FALSE(mayEnable(seen));
    TEST_ASSERT_FALSE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::TelemetryStale), static_cast<int>(trip(seen)));
}

void test_shared_missing_control_reads_stop_pulses(void) {
    auto seen = guardedStepDir();
    seen.controlsFresh = false;
    assertState(State::MonitorSilent, seen);
    TEST_ASSERT_FALSE(mayContinue(seen));
}

void test_shared_stale_controls_are_not_trusted_for_their_value(void) {
    auto seen = guardedStepDir();
    seen.controlsFresh = false;
    seen.modbusEnable = 1;
    assertState(State::MonitorSilent, seen);
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::TelemetryStale), static_cast<int>(trip(seen)));
}

void test_shared_drive_taken_out_of_step_dir_stops_pulses(void) {
    // The PC guard stops the motor by taking it out of STEP/DIR control.
    auto seen = guardedStepDir();
    seen.modbusEnable = 1;
    assertState(State::DriveInRs485, seen);
    TEST_ASSERT_FALSE(mayEnable(seen));
    TEST_ASSERT_FALSE(mayContinue(seen));
    TEST_ASSERT_EQUAL(static_cast<int>(Fault::DriveNotStepDir), static_cast<int>(trip(seen)));
}

void test_shared_unread_control_register_blocks_pulses(void) {
    auto seen = guardedStepDir();
    seen.modbusEnable = UINT16_MAX;
    TEST_ASSERT_FALSE(mayEnable(seen));
    TEST_ASSERT_FALSE(mayContinue(seen));
}

// ── Telemetry trips on every HAT board ────────────────────────────────────

void test_drive_alarm_refuses_enable_and_trips(void) {
    for (const bool shared : {false, true}) {
        auto seen = shared ? guardedStepDir() : ownedStepDir();
        seen.alarm = 0x01;
        assertState(State::DriveAlarm, seen);
        TEST_ASSERT_FALSE(mayEnable(seen));
        TEST_ASSERT_FALSE(mayContinue(seen));
        TEST_ASSERT_EQUAL(static_cast<int>(Fault::Alarm), static_cast<int>(trip(seen)));
    }
}

void test_battery_warning_is_not_a_drive_fault(void) {
    auto seen = ownedStepDir();
    seen.alarm = step_dir_interlock::batteryWarning;
    assertState(State::StepDir, seen);
}

// The shared motor_supply window: a 20 V supply that reads 19.8 V still
// moves; a missing or failing supply and one above the drive's rating do not.
void test_supply_outside_its_window_refuses_enable_and_trips(void) {
    auto seen = ownedStepDir();
    for (const float volts : {motor_supply::minimumVolts, 19.8f, motor_supply::maximumVolts}) {
        seen.supplyVolts = volts;
        assertState(State::StepDir, seen);
    }
    for (const float volts : {0.0f, 17.9f, 36.5f}) {
        seen.supplyVolts = volts;
        assertState(State::SupplyVoltage, seen);
        TEST_ASSERT_FALSE(mayEnable(seen));
        TEST_ASSERT_EQUAL(static_cast<int>(Fault::SupplyVoltage), static_cast<int>(trip(seen)));
    }
}

void test_stale_telemetry_cannot_trip_on_its_old_values(void) {
    auto seen = ownedStepDir();
    seen.telemetryFresh = false;
    seen.controlsFresh = false;
    seen.alarm = 0x01;
    seen.supplyVolts = 40;
    assertState(State::HatSilent, seen);
}

void test_rs485_control_takes_precedence_over_telemetry_trips(void) {
    auto seen = ownedStepDir();
    seen.modbusEnable = 1;
    seen.alarm = 0x01;
    assertState(State::DriveInRs485, seen);
}

void test_every_state_and_fault_has_a_reason(void) {
    auto seen = ownedStepDir();
    TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(Observation{})[0]);
    for (const bool shared : {false, true}) {
        seen.receiveOnly = shared;
        TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(seen)[0]);
        auto rs485 = seen;
        rs485.modbusEnable = 1;
        TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(rs485)[0]);
    }
    for (const auto fault : {Fault::None, Fault::TelemetryStale, Fault::Alarm,
                             Fault::SupplyVoltage, Fault::DriveNotStepDir})
        TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(fault)[0]);
}

void test_fault_codes_match_the_rig_tools(void) {
    // software/scripts/hil/monitor.py names code 16.
    TEST_ASSERT_EQUAL_UINT8(16, static_cast<uint8_t>(Fault::DriveNotStepDir));
    TEST_ASSERT_EQUAL_UINT8(2, static_cast<uint8_t>(Fault::TelemetryStale));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_board_without_hat_moves_on_its_own_sensors);
    RUN_TEST(test_other_master_before_detection_is_still_no_hat);
    RUN_TEST(test_owned_step_dir_drive_allows_pulses);
    RUN_TEST(test_owned_drive_in_rs485_control_refuses_enable_and_trips);
    RUN_TEST(test_owned_enable_needs_a_fresh_control_read);
    RUN_TEST(test_owned_stale_controls_are_not_trusted_for_their_value);
    RUN_TEST(test_owned_lost_readings_keep_running_motion_on_board_sensors);
    RUN_TEST(test_owned_unread_control_register_refuses_enable);
    RUN_TEST(test_guarded_step_dir_drive_allows_pulses);
    RUN_TEST(test_shared_silent_telemetry_stops_pulses);
    RUN_TEST(test_shared_missing_control_reads_stop_pulses);
    RUN_TEST(test_shared_stale_controls_are_not_trusted_for_their_value);
    RUN_TEST(test_shared_drive_taken_out_of_step_dir_stops_pulses);
    RUN_TEST(test_shared_unread_control_register_blocks_pulses);
    RUN_TEST(test_drive_alarm_refuses_enable_and_trips);
    RUN_TEST(test_battery_warning_is_not_a_drive_fault);
    RUN_TEST(test_supply_outside_its_window_refuses_enable_and_trips);
    RUN_TEST(test_stale_telemetry_cannot_trip_on_its_old_values);
    RUN_TEST(test_rs485_control_takes_precedence_over_telemetry_trips);
    RUN_TEST(test_every_state_and_fault_has_a_reason);
    RUN_TEST(test_fault_codes_match_the_rig_tools);
    return UNITY_END();
}
