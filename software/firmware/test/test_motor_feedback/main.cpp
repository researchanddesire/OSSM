#include <unity.h>

#include <climits>

#include "motor_feedback_logic.h"

void setUp() {}
void tearDown() {}

void test_encoder_wrap_in_both_directions() {
    TEST_ASSERT_EQUAL_INT64(16, motor_feedback_logic::encoderDelta(
                                   INT32_MIN + 7, INT32_MAX - 8));
    TEST_ASSERT_EQUAL_INT64(-16, motor_feedback_logic::encoderDelta(
                                    INT32_MAX - 8, INT32_MIN + 7));
    TEST_ASSERT_EQUAL_INT64(-150000, motor_feedback_logic::encoderDelta(
                                        -100000, 50000));
}

void test_encoder_units_are_independent_of_electronic_gear() {
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, 40.0,
        motor_feedback_logic::nativePositionMm(42768, 10000, 1, 40.0));
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, -10.0,
        motor_feedback_logic::nativePositionMm(18192, 10000, -1, 40.0));
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, 80.0,
        motor_feedback_logic::nativePositionMm(42768, 10000, 1, 80.0));
}

void test_learned_polarity_handles_both_driver_directions() {
    TEST_ASSERT_EQUAL_INT8(1, motor_feedback_logic::learnNativePolarity(
        10000, 18192, 0, 200, 800.0, 100.0));
    TEST_ASSERT_EQUAL_INT8(-1, motor_feedback_logic::learnNativePolarity(
        10000, 18192, 0, -200, 800.0, 100.0));
    TEST_ASSERT_EQUAL_INT8(-1, motor_feedback_logic::learnNativePolarity(
        10000, 1808, 200, 400, 800.0, 100.0));
}

void test_tiny_or_inconsistent_homing_travel_cannot_set_polarity() {
    TEST_ASSERT_EQUAL_INT8(0, motor_feedback_logic::learnNativePolarity(
        0, 2048, 0, 50, 800.0, 100.0));
    TEST_ASSERT_EQUAL_INT8(0, motor_feedback_logic::learnNativePolarity(
        0, 10, 0, 200, 800.0, 100.0));
    TEST_ASSERT_EQUAL_INT8(0, motor_feedback_logic::learnNativePolarity(
        0, 32768, 0, 200, 800.0, 100.0));
    TEST_ASSERT_EQUAL_INT8(0, motor_feedback_logic::learnNativePolarity(
        0, 8192, 0, 200, 0.0, 100.0));
}

void test_polarity_learning_handles_encoder_wrap() {
    TEST_ASSERT_EQUAL_INT8(-1, motor_feedback_logic::learnNativePolarity(
        INT32_MAX - 4095, INT32_MIN + 4096, 0, -200, 800.0, 100.0));
}

void test_native_and_stroke_engine_frames_keep_the_same_physical_home() {
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, 0.0,
        motor_feedback_logic::positionInFrameMm(0.0, false, 6.0));
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, -6.0,
        motor_feedback_logic::positionInFrameMm(0.0, true, 6.0));
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, 94.0,
        motor_feedback_logic::positionInFrameMm(-100.0, true, 6.0));
    TEST_ASSERT_DOUBLE_WITHIN(0.00001, -100.0,
        motor_feedback_logic::positionInFrameMm(94.0, true, 6.0));
}

void test_home_reference_waits_for_mechanical_settling_after_last_step() {
    motor_feedback_logic::StationaryEncoderWindow window;
    constexpr double halfStep = motor_feedback_logic::encoderCountsPerRevolution / (2 * 800);
    // A stock encoder still traveled 149 counts after the former home latch.
    TEST_ASSERT_FALSE(window.update(12, 100, -14932, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(13, 120, -15001, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(14, 140, -15080, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(15, 160, -15081, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(15, 400, -15081, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(16, 180, -15080, halfStep, 60));
    TEST_ASSERT_TRUE(window.update(17, 200, -15081, halfStep, 60));
    window.reset();
    TEST_ASSERT_FALSE(window.update(18, 220, -15081, halfStep, 60));
    TEST_ASSERT_FALSE(window.update(19, 340, -15081, halfStep, 60));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_encoder_wrap_in_both_directions);
    RUN_TEST(test_encoder_units_are_independent_of_electronic_gear);
    RUN_TEST(test_learned_polarity_handles_both_driver_directions);
    RUN_TEST(test_tiny_or_inconsistent_homing_travel_cannot_set_polarity);
    RUN_TEST(test_polarity_learning_handles_encoder_wrap);
    RUN_TEST(test_native_and_stroke_engine_frames_keep_the_same_physical_home);
    RUN_TEST(test_home_reference_waits_for_mechanical_settling_after_last_step);
    return UNITY_END();
}
