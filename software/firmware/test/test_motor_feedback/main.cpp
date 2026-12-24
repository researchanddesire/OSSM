#include <unity.h>

#include <climits>
#include <cmath>
#include <initializer_list>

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

// Standing still is what the home's position reference and the reviewed reset
// of a fault are both taken from: 0.25 mm at most, over 30 ms here.
constexpr double quarterMm = 819.2 * 0.25;
constexpr uint32_t dwellMs = 30;

void test_standing_still_requires_distinct_samples_and_dwell() {
    motor_feedback_logic::StationaryEncoderWindow window;
    TEST_ASSERT_FALSE(window.update(1, 100, 10000, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(2, 110, 10003, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(3, 120, 10002, quarterMm, dwellMs));
    TEST_ASSERT_TRUE(window.update(4, 130, 10001, quarterMm, dwellMs));
}

void test_cached_samples_cannot_prove_standing_still() {
    motor_feedback_logic::StationaryEncoderWindow window;
    TEST_ASSERT_FALSE(window.update(1, 100, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(1, 150, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(1, 190, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(2, 195, 0, quarterMm, dwellMs));
    TEST_ASSERT_TRUE(window.update(3, 200, 0, quarterMm, dwellMs));
}

void test_movement_restarts_the_dwell() {
    motor_feedback_logic::StationaryEncoderWindow window;
    TEST_ASSERT_FALSE(window.update(1, 100, 0, 200, dwellMs));
    TEST_ASSERT_FALSE(window.update(2, 120, 100, 200, dwellMs));
    // Total variation reaches exactly the limit: reject the moving dwell.
    TEST_ASSERT_FALSE(window.update(3, 140, 200, 200, dwellMs));
    TEST_ASSERT_FALSE(window.update(4, 160, 200, 200, dwellMs));
    TEST_ASSERT_TRUE(window.update(5, 180, 200, 200, dwellMs));
    // Moving again takes the proof back until the next whole dwell.
    TEST_ASSERT_FALSE(window.update(6, 200, 401, 200, dwellMs));
    TEST_ASSERT_FALSE(window.update(7, 220, 401, 200, dwellMs));
    TEST_ASSERT_TRUE(window.update(8, 240, 401, 200, dwellMs));
}

void test_large_sample_gap_cannot_bridge_the_dwell() {
    motor_feedback_logic::StationaryEncoderWindow window;
    TEST_ASSERT_FALSE(window.update(1, 100, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(2, 120, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(3, 221, 0, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(4, 241, 0, quarterMm, dwellMs));
    TEST_ASSERT_TRUE(window.update(5, 261, 0, quarterMm, dwellMs));
}

void test_dwell_handles_encoder_and_millis_wrap() {
    motor_feedback_logic::StationaryEncoderWindow window;
    TEST_ASSERT_FALSE(window.update(1, UINT32_MAX - 19, INT32_MAX - 3, quarterMm, dwellMs));
    TEST_ASSERT_FALSE(window.update(2, 0, INT32_MIN + 2, quarterMm, dwellMs));
    TEST_ASSERT_TRUE(window.update(3, 20, INT32_MIN + 4, quarterMm, dwellMs));
    window.reset();
    TEST_ASSERT_FALSE(window.update(4, 40, INT32_MIN + 4, quarterMm, dwellMs));
}

void test_invalid_inputs_cannot_prove_standing_still() {
    motor_feedback_logic::StationaryEncoderWindow window;
    for (uint32_t at = 100; at <= 200; at += 20) TEST_ASSERT_FALSE(window.update(0, at, 0, quarterMm, dwellMs));
    uint32_t sequence = 0;
    for (const double span : {0.0, -1.0, double(NAN), double(INFINITY)}) {
        for (uint32_t at = 100; at <= 200; at += 20)
            TEST_ASSERT_FALSE(window.update(++sequence, at, 0, span, dwellMs));
    }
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
    RUN_TEST(test_standing_still_requires_distinct_samples_and_dwell);
    RUN_TEST(test_cached_samples_cannot_prove_standing_still);
    RUN_TEST(test_movement_restarts_the_dwell);
    RUN_TEST(test_large_sample_gap_cannot_bridge_the_dwell);
    RUN_TEST(test_dwell_handles_encoder_and_millis_wrap);
    RUN_TEST(test_invalid_inputs_cannot_prove_standing_still);
    RUN_TEST(test_home_reference_waits_for_mechanical_settling_after_last_step);
    return UNITY_END();
}
