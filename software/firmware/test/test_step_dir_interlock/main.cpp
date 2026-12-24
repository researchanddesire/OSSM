#include <unity.h>

#include <initializer_list>

#include "step_dir_interlock.h"

using step_dir_interlock::Fault;
using step_dir_interlock::Observation;
using step_dir_interlock::State;

void setUp(void) {}
void tearDown(void) {}

namespace {

// A HAT that polls its own servo, which reports STEP/DIR control.
Observation ownBus() {
    Observation seen;
    seen.hatDetected = true;
    seen.telemetryFresh = true;
    seen.controlsFresh = true;
    seen.modbusEnable = 0;
    return seen;
}

// The Test Rig arrangement: an independent guard polls and the HAT listens.
Observation sharedBus() {
    auto seen = ownBus();
    seen.receiveOnly = true;
    return seen;
}

void assertState(State expected, const Observation &seen) {
    TEST_ASSERT_EQUAL(static_cast<int>(expected),
                      static_cast<int>(step_dir_interlock::evaluate(seen)));
}

bool pulsesAllowed(const Observation &seen) {
    return step_dir_interlock::pulsesAllowed(step_dir_interlock::evaluate(seen));
}

void assertFault(Fault expected, const Observation &seen, bool motorInUse) {
    TEST_ASSERT_EQUAL(static_cast<int>(expected),
                      static_cast<int>(step_dir_interlock::faultWhileEnabled(seen, motorInUse)));
}

}  // namespace

// ── No HAT ────────────────────────────────────────────────────────────────

void test_board_without_a_hat_moves_and_never_faults(void) {
    const Observation seen;
    assertState(State::NoHat, seen);
    TEST_ASSERT_TRUE(pulsesAllowed(seen));
    assertFault(Fault::None, seen, true);
    assertFault(Fault::None, seen, false);
}

void test_other_master_before_detection_is_a_board_without_a_hat(void) {
    // Bytes of another master are on the bus and no servo reply was decoded.
    auto seen = sharedBus();
    seen.hatDetected = false;
    assertState(State::NoHat, seen);
    TEST_ASSERT_TRUE(pulsesAllowed(seen));
    assertFault(Fault::None, seen, true);
}

void test_required_hat_that_never_answered_refuses_pulses(void) {
    Observation seen;
    seen.hatRequired = true;
    assertState(State::HatMissing, seen);
    TEST_ASSERT_FALSE(pulsesAllowed(seen));
    // Nothing was enabled, so there is nothing to stop.
    assertFault(Fault::None, seen, true);
}

void test_required_hat_that_answers_is_judged_by_its_readings(void) {
    for (auto seen : {ownBus(), sharedBus()}) {
        seen.hatRequired = true;
        assertState(State::Ready, seen);
        seen.telemetryFresh = false;
        assertState(State::MonitorSilent, seen);
    }
}

// ── The same condition on both buses ──────────────────────────────────────

void test_servo_in_step_dir_control_gets_pulses(void) {
    for (const auto &seen : {ownBus(), sharedBus()}) {
        assertState(State::Ready, seen);
        TEST_ASSERT_TRUE(pulsesAllowed(seen));
        assertFault(Fault::None, seen, true);
        assertFault(Fault::None, seen, false);
    }
}

void test_servo_in_rs485_control_never_gets_pulses(void) {
    // It would store them and run them when control is handed back.
    for (auto seen : {ownBus(), sharedBus()}) {
        seen.modbusEnable = 1;
        assertState(State::DriveNotStepDir, seen);
        TEST_ASSERT_FALSE(pulsesAllowed(seen));
        assertFault(Fault::DriveNotStepDir, seen, true);
    }
}

void test_silent_telemetry_refuses_pulses(void) {
    for (auto seen : {ownBus(), sharedBus()}) {
        seen.telemetryFresh = false;
        assertState(State::MonitorSilent, seen);
        TEST_ASSERT_FALSE(pulsesAllowed(seen));
        assertFault(Fault::TelemetryStale, seen, true);
    }
}

void test_missing_control_reads_refuse_pulses(void) {
    // Telemetry alone omits register 0 and cannot show who has control.
    for (auto seen : {ownBus(), sharedBus()}) {
        seen.controlsFresh = false;
        assertState(State::MonitorSilent, seen);
        TEST_ASSERT_FALSE(pulsesAllowed(seen));
        assertFault(Fault::TelemetryStale, seen, true);
    }
}

void test_stale_controls_are_not_trusted_for_their_value(void) {
    for (auto seen : {ownBus(), sharedBus()}) {
        seen.controlsFresh = false;
        for (const uint16_t value : {0, 1}) {
            seen.modbusEnable = value;
            assertState(State::MonitorSilent, seen);
        }
        assertFault(Fault::TelemetryStale, seen, true);
    }
}

void test_only_register_0_equal_to_zero_is_step_dir_control(void) {
    for (auto seen : {ownBus(), sharedBus()}) {
        for (const uint16_t value : {uint16_t(1), uint16_t(2), uint16_t(0x100), uint16_t(UINT16_MAX)}) {
            seen.modbusEnable = value;
            assertState(State::DriveNotStepDir, seen);
            TEST_ASSERT_FALSE(pulsesAllowed(seen));
        }
    }
}

// ── When an enabled motor is stopped ──────────────────────────────────────

void test_shared_bus_stops_an_idle_motor_too(void) {
    // The other master takes the motor over to stop it, whatever this board
    // is doing.
    auto seen = sharedBus();
    seen.modbusEnable = 1;
    assertFault(Fault::DriveNotStepDir, seen, false);
    seen.telemetryFresh = false;
    assertFault(Fault::TelemetryStale, seen, false);
}

void test_own_bus_leaves_a_motor_switched_off_in_the_menu_alone(void) {
    // Enabled after the boot home and holding its place. Switching the motor's
    // power off and on there must not need a restart of the OSSM: the lost
    // home is noticed and the next mode homes first.
    auto seen = ownBus();
    seen.telemetryFresh = false;
    seen.controlsFresh = false;
    assertFault(Fault::None, seen, false);
    // It still may not be sent a pulse.
    TEST_ASSERT_FALSE(pulsesAllowed(seen));
    seen = ownBus();
    seen.modbusEnable = 1;
    assertFault(Fault::None, seen, false);
    TEST_ASSERT_FALSE(pulsesAllowed(seen));
}

void test_own_bus_stops_a_motor_that_is_in_use(void) {
    auto seen = ownBus();
    seen.telemetryFresh = false;
    assertFault(Fault::TelemetryStale, seen, true);
    seen = ownBus();
    seen.modbusEnable = 1;
    assertFault(Fault::DriveNotStepDir, seen, true);
}

// ── What people and tools read ────────────────────────────────────────────

void test_every_state_and_fault_has_a_reason(void) {
    for (const bool shared : {false, true}) {
        for (const auto state : {State::NoHat, State::HatMissing, State::Ready,
                                 State::MonitorSilent, State::DriveNotStepDir})
            TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(state, shared)[0]);
        for (const auto fault : {Fault::None, Fault::TelemetryStale, Fault::MonitorNotRunning,
                                 Fault::DriveNotStepDir})
            TEST_ASSERT_NOT_EQUAL(0, step_dir_interlock::reason(fault, shared)[0]);
    }
}

void test_reasons_name_the_master_only_on_a_shared_bus(void) {
    TEST_ASSERT_EQUAL_STRING("OSSM HAT monitors the motor; moving on STEP/DIR",
                             step_dir_interlock::reason(State::Ready, false));
    TEST_ASSERT_EQUAL_STRING("Another RS485 master guards the motor; moving on STEP/DIR",
                             step_dir_interlock::reason(State::Ready, true));
    // The customer's bus: what to do about it.
    TEST_ASSERT_EQUAL_STRING("OSSM HAT feedback lost. Check motor power and RS485.",
                             step_dir_interlock::reason(State::MonitorSilent, false));
    TEST_ASSERT_EQUAL_STRING("Motor is under RS485 control. Turn the motor power off and on.",
                             step_dir_interlock::reason(State::DriveNotStepDir, false));
}

void test_fault_numbers_match_the_rig_tools(void) {
    // software/scripts/hil/monitor.py names code 16.
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(Fault::None));
    TEST_ASSERT_EQUAL_UINT8(2, static_cast<uint8_t>(Fault::TelemetryStale));
    TEST_ASSERT_EQUAL_UINT8(4, static_cast<uint8_t>(Fault::MonitorNotRunning));
    TEST_ASSERT_EQUAL_UINT8(16, static_cast<uint8_t>(Fault::DriveNotStepDir));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_board_without_a_hat_moves_and_never_faults);
    RUN_TEST(test_other_master_before_detection_is_a_board_without_a_hat);
    RUN_TEST(test_required_hat_that_never_answered_refuses_pulses);
    RUN_TEST(test_required_hat_that_answers_is_judged_by_its_readings);
    RUN_TEST(test_servo_in_step_dir_control_gets_pulses);
    RUN_TEST(test_servo_in_rs485_control_never_gets_pulses);
    RUN_TEST(test_silent_telemetry_refuses_pulses);
    RUN_TEST(test_missing_control_reads_refuse_pulses);
    RUN_TEST(test_stale_controls_are_not_trusted_for_their_value);
    RUN_TEST(test_only_register_0_equal_to_zero_is_step_dir_control);
    RUN_TEST(test_shared_bus_stops_an_idle_motor_too);
    RUN_TEST(test_own_bus_leaves_a_motor_switched_off_in_the_menu_alone);
    RUN_TEST(test_own_bus_stops_a_motor_that_is_in_use);
    RUN_TEST(test_every_state_and_fault_has_a_reason);
    RUN_TEST(test_reasons_name_the_master_only_on_a_shared_bus);
    RUN_TEST(test_fault_numbers_match_the_rig_tools);
    return UNITY_END();
}
