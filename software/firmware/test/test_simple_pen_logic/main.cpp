#include <unity.h>
#include "simple_pen_logic.h"

void setUp(void) {}
void tearDown(void) {}

// ─── calculateSpeed ───

void test_calculateSpeed_zero_percent(void) {
    // 0% → 0
    float result = simple_pen_logic::calculateSpeed(0.0f, 500.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, result);
}

void test_calculateSpeed_100_percent(void) {
    // 100%, maxSpeed=500, stepsPerMm=10 → 10*500*100/100 = 5000
    float result = simple_pen_logic::calculateSpeed(100.0f, 500.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, result);
}

void test_calculateSpeed_50_percent(void) {
    // 50%, maxSpeed=500, stepsPerMm=10 → 2500
    float result = simple_pen_logic::calculateSpeed(50.0f, 500.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(2500.0f, result);
}

// ─── calculateAcceleration ───

void test_calculateAcceleration_zero_percent(void) {
    // 0% → 0
    float result = simple_pen_logic::calculateAcceleration(0.0f, 500.0f, 100.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, result);
}

void test_calculateAcceleration_100_percent(void) {
    // 100%, maxSpeed=500, scaling=100, stepsPerMm=10 → 10*500*100*100/100 = 500000
    float result = simple_pen_logic::calculateAcceleration(100.0f, 500.0f, 100.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(500000.0f, result);
}

void test_calculateAcceleration_50_percent(void) {
    // 50% → quadratic: 10*500*50*50/100 = 125000
    float result = simple_pen_logic::calculateAcceleration(50.0f, 500.0f, 100.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(125000.0f, result);
}

// ─── isInDeadZone ───

void test_isInDeadZone_below_threshold(void) {
    // knob=1.0, deadZone=2.0 → true
    TEST_ASSERT_TRUE(simple_pen_logic::isInDeadZone(1.0f, 2.0f));
}

void test_isInDeadZone_above_threshold(void) {
    // knob=3.0, deadZone=2.0 → false
    TEST_ASSERT_FALSE(simple_pen_logic::isInDeadZone(3.0f, 2.0f));
}

void test_isInDeadZone_at_threshold(void) {
    // knob=2.0, deadZone=2.0 → false (not strictly less)
    TEST_ASSERT_FALSE(simple_pen_logic::isInDeadZone(2.0f, 2.0f));
}

// ─── strokeTakesSpeed ───

void test_strokeTakesSpeed_from_a_tenth_on(void) {
    TEST_ASSERT_FALSE(simple_pen_logic::strokeTakesSpeed(200.0f, 219.0f, -3000));
    TEST_ASSERT_FALSE(simple_pen_logic::strokeTakesSpeed(200.0f, 181.0f, -3000));
    TEST_ASSERT_TRUE(simple_pen_logic::strokeTakesSpeed(200.0f, 221.0f, -3000));
    TEST_ASSERT_TRUE(simple_pen_logic::strokeTakesSpeed(200.0f, 179.0f, 3000));
}

// 30 ms at 20000 steps/s are 600 steps.
void test_strokeTakesSpeed_not_in_the_last_30_ms(void) {
    TEST_ASSERT_TRUE(simple_pen_logic::strokeTakesSpeed(20000.0f, 200.0f, -601));
    TEST_ASSERT_FALSE(simple_pen_logic::strokeTakesSpeed(20000.0f, 200.0f, -599));
    TEST_ASSERT_FALSE(simple_pen_logic::strokeTakesSpeed(20000.0f, 200.0f, 599));
}

// Without a stroke of its own, a session starts none here.
void test_strokeTakesSpeed_not_before_the_first_stroke(void) {
    TEST_ASSERT_FALSE(simple_pen_logic::strokeTakesSpeed(0.0f, 20000.0f, -3000));
}

// ─── stopStillRuns ───

void test_stopStillRuns_waits_for_the_brake(void) {
    TEST_ASSERT_TRUE(simple_pen_logic::stopStillRuns(true, true));
    TEST_ASSERT_FALSE(simple_pen_logic::stopStillRuns(true, false));
    // A stroke that was never stopped goes on, moving or not.
    TEST_ASSERT_FALSE(simple_pen_logic::stopStillRuns(false, true));
    TEST_ASSERT_FALSE(simple_pen_logic::stopStillRuns(false, false));
}

// Why the loop has to look: its pause after Speed 0 is 100 ms.
void test_a_slow_stop_outlasts_the_pause(void) {
    const auto speed = [](float percent) { return simple_pen_logic::calculateSpeed(percent, 1000.0f, 20.0f); };
    const auto brake = [](float percent) { return simple_pen_logic::calculateAcceleration(percent, 1000.0f, 100.0f, 20.0f); };
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.2f, speed(5.0f) / brake(5.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.05f, speed(20.0f) / brake(20.0f));
    // What is left of 5 % after 100 ms, braked as for 1 %: over 30 mm.
    const float left = speed(5.0f) - 0.1f * brake(5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 31.25f, left * left / (2 * brake(1.0f)) / 20.0f);
}

// ─── calculateTarget ───

void test_calculateTarget_forward(void) {
    // isForward=true, stroke=50%, measured=10000 → -abs(0.5*10000) = -5000
    int32_t result = simple_pen_logic::calculateTarget(true, 50.0f, 10000.0f);
    TEST_ASSERT_EQUAL_INT32(-5000, result);
}

void test_calculateTarget_backward(void) {
    // isForward=false → 0
    int32_t result = simple_pen_logic::calculateTarget(false, 50.0f, 10000.0f);
    TEST_ASSERT_EQUAL_INT32(0, result);
}

// ─── targetOnTheWay ───

void test_targetOnTheWay_takes_a_smaller_stroke(void) {
    // The stroke began with 100 % of 3200 steps.
    TEST_ASSERT_EQUAL_INT32(-640, simple_pen_logic::targetOnTheWay(-3200, true, 20.0f, 3200.0f));
    TEST_ASSERT_EQUAL_INT32(0, simple_pen_logic::targetOnTheWay(-3200, true, 0.0f, 3200.0f));
}

void test_targetOnTheWay_leaves_a_larger_one_to_the_next_stroke(void) {
    TEST_ASSERT_EQUAL_INT32(-640, simple_pen_logic::targetOnTheWay(-640, true, 20.0f, 3200.0f));
    TEST_ASSERT_EQUAL_INT32(-640, simple_pen_logic::targetOnTheWay(-640, true, 100.0f, 3200.0f));
}

void test_targetOnTheWay_leaves_the_way_back(void) {
    TEST_ASSERT_EQUAL_INT32(0, simple_pen_logic::targetOnTheWay(0, false, 20.0f, 3200.0f));
}

// ─── isStrokeOver ───

void test_isStrokeOver_at_its_end_or_past_it(void) {
    // On the way out the steps are negative.
    TEST_ASSERT_FALSE(simple_pen_logic::isStrokeOver(-1, true));
    TEST_ASSERT_TRUE(simple_pen_logic::isStrokeOver(0, true));
    TEST_ASSERT_TRUE(simple_pen_logic::isStrokeOver(1, true));
    TEST_ASSERT_FALSE(simple_pen_logic::isStrokeOver(1, false));
    TEST_ASSERT_TRUE(simple_pen_logic::isStrokeOver(0, false));
}

// ─── calculateStrokeDistance ───

void test_calculateStrokeDistance_full_stroke(void) {
    // stroke=100%, measured=10000, stepsPerMm=10 → (1.0*10000/10)/1000 = 1.0
    double result = simple_pen_logic::calculateStrokeDistance(100.0f, 10000.0f, 10.0f);
    TEST_ASSERT_DOUBLE_WITHIN(0.0001, 1.0, result);
}

void test_calculateStrokeDistance_half_stroke(void) {
    // stroke=50% → 0.5
    double result = simple_pen_logic::calculateStrokeDistance(50.0f, 10000.0f, 10.0f);
    TEST_ASSERT_DOUBLE_WITHIN(0.0001, 0.5, result);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();

    RUN_TEST(test_calculateSpeed_zero_percent);
    RUN_TEST(test_calculateSpeed_100_percent);
    RUN_TEST(test_calculateSpeed_50_percent);

    RUN_TEST(test_calculateAcceleration_zero_percent);
    RUN_TEST(test_calculateAcceleration_100_percent);
    RUN_TEST(test_calculateAcceleration_50_percent);

    RUN_TEST(test_isInDeadZone_below_threshold);
    RUN_TEST(test_isInDeadZone_above_threshold);
    RUN_TEST(test_isInDeadZone_at_threshold);

    RUN_TEST(test_strokeTakesSpeed_from_a_tenth_on);
    RUN_TEST(test_strokeTakesSpeed_not_in_the_last_30_ms);
    RUN_TEST(test_strokeTakesSpeed_not_before_the_first_stroke);

    RUN_TEST(test_stopStillRuns_waits_for_the_brake);
    RUN_TEST(test_a_slow_stop_outlasts_the_pause);

    RUN_TEST(test_calculateTarget_forward);
    RUN_TEST(test_calculateTarget_backward);

    RUN_TEST(test_targetOnTheWay_takes_a_smaller_stroke);
    RUN_TEST(test_targetOnTheWay_leaves_a_larger_one_to_the_next_stroke);
    RUN_TEST(test_targetOnTheWay_leaves_the_way_back);

    RUN_TEST(test_isStrokeOver_at_its_end_or_past_it);

    RUN_TEST(test_calculateStrokeDistance_full_stroke);
    RUN_TEST(test_calculateStrokeDistance_half_stroke);

    return UNITY_END();
}
