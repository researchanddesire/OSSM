#include <unity.h>
#include "guard_logic.h"

void setUp(void) {}
void tearDown(void) {}

// ─── isPreflightSafeLogic ───

void test_isPreflightSafe_knob_near_zero(void) {
    // potReading=0.5, deadZone=2.0 → true (safe, knob near zero)
    TEST_ASSERT_TRUE(guard_logic::isPreflightSafeLogic(0.5f, 2.0f));
}

void test_isPreflightSafe_knob_too_high(void) {
    // potReading=5.0, deadZone=2.0 → false (not safe)
    TEST_ASSERT_FALSE(guard_logic::isPreflightSafeLogic(5.0f, 2.0f));
}

void test_isPreflightSafe_knob_at_deadzone(void) {
    // potReading=2.0, deadZone=2.0 → false (not strictly less)
    TEST_ASSERT_FALSE(guard_logic::isPreflightSafeLogic(2.0f, 2.0f));
}

void test_a_bluetooth_start_with_the_knob_out_of_the_speed_path_does_not_wait_for_the_knob(void) {
    // Started over Bluetooth, knob not the speed limit: the mode starts at
    // Bluetooth speed 0, so a knob left at 40 % does not hold it.
    TEST_ASSERT_TRUE(guard_logic::startsUnderBluetoothSpeed(true, false));
    TEST_ASSERT_TRUE(guard_logic::isPreflightSafeLogic(40.0f, 1.0f, true));
    // The knob limits the Bluetooth speed, or the start came from the
    // button: the knob still has to be at zero.
    TEST_ASSERT_FALSE(guard_logic::startsUnderBluetoothSpeed(true, true));
    TEST_ASSERT_FALSE(guard_logic::startsUnderBluetoothSpeed(false, false));
    TEST_ASSERT_FALSE(guard_logic::isPreflightSafeLogic(40.0f, 1.0f, false));
    TEST_ASSERT_TRUE(guard_logic::isPreflightSafeLogic(0.5f, 1.0f, false));
}

// ─── isNotHomedLogic ───

void test_isNotHomed_when_homed(void) {
    // isHomed=true → false
    TEST_ASSERT_FALSE(guard_logic::isNotHomedLogic(true));
}

void test_isNotHomed_when_not_homed(void) {
    // isHomed=false → true
    TEST_ASSERT_TRUE(guard_logic::isNotHomedLogic(false));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();

    RUN_TEST(test_isPreflightSafe_knob_near_zero);
    RUN_TEST(test_isPreflightSafe_knob_too_high);
    RUN_TEST(test_isPreflightSafe_knob_at_deadzone);
    RUN_TEST(test_a_bluetooth_start_with_the_knob_out_of_the_speed_path_does_not_wait_for_the_knob);

    RUN_TEST(test_isNotHomed_when_homed);
    RUN_TEST(test_isNotHomed_when_not_homed);

    return UNITY_END();
}
