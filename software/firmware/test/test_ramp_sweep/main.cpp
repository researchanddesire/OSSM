#include <unity.h>

#include <cmath>

#include "ramp_sweep_logic.h"

using namespace ramp_sweep;

void setUp() {}
void tearDown() {}

constexpr float mmPerRev = 40.0f;  // 20-tooth GT2 pulley

// Manual v2.55: below 60000 the drive ramps; 600xx is feed-forward xx %.
void test_register_meaning() {
    TEST_ASSERT_TRUE(ramps(20000));
    TEST_ASSERT_TRUE(ramps(59999));
    TEST_ASSERT_FALSE(ramps(60000));
    TEST_ASSERT_EQUAL(-1, feedForwardPercent(20000));
    TEST_ASSERT_EQUAL(0, feedForwardPercent(60000));
    TEST_ASSERT_EQUAL(98, feedForwardPercent(60098));
}

void test_allowed_range() {
    TEST_ASSERT_FALSE(valueAllowed(0));
    TEST_ASSERT_FALSE(valueAllowed(999));
    TEST_ASSERT_TRUE(valueAllowed(1000));
    TEST_ASSERT_TRUE(valueAllowed(60098));
    TEST_ASSERT_FALSE(valueAllowed(60099));
}

// 20000 (r/min)/s on a 40 mm pulley: 333 rev/s^2, 13 333 mm/s^2.
void test_ramp_in_carriage_units() {
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 13333.3f, rampMmPerS2(20000, mmPerRev));
    TEST_ASSERT_TRUE(std::isinf(rampMmPerS2(60000, mmPerRev)));
}

void test_overshoot_bound() {
    // 500 mm/s into 3333 mm/s^2 (5000): 37.5 mm.
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 37.5f, predictedOvershootMm(500, 5000, mmPerRev));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, predictedOvershootMm(900, 60000, mmPerRev));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, predictedOvershootMm(NAN, 5000, mmPerRev));
}

void test_plans() {
    Step steps[128];
    TEST_ASSERT_EQUAL(12, buildPlan(Program::Quick, 20000, steps, 128));
    TEST_ASSERT_EQUAL(20000, steps[0].value);  // the drive's own value first
    TEST_ASSERT_EQUAL(30, steps[0].speedPercent);
    TEST_ASSERT_EQUAL(60000, steps[11].value);
    TEST_ASSERT_EQUAL(42, buildPlan(Program::RampSweep, 20000, steps, 128));
    TEST_ASSERT_EQUAL(20, buildPlan(Program::FeedForward, 20000, steps, 128));
    TEST_ASSERT_EQUAL(60098, steps[19].value);
    TEST_ASSERT_EQUAL(105, buildPlan(Program::Full, 20000, steps, 128));
    for (size_t i = 0; i < 105; ++i) {
        TEST_ASSERT_TRUE(valueAllowed(steps[i].value));
        TEST_ASSERT_TRUE(steps[i].pattern < patternCount);
        // Register value is the outer loop: it never comes back.
        if (i > 0) TEST_ASSERT_TRUE(steps[i].value >= steps[i - 1].value);
    }
    // Capacity is respected; an unusable original is left out.
    TEST_ASSERT_EQUAL(5, buildPlan(Program::Full, 20000, steps, 5));
    TEST_ASSERT_EQUAL(9, buildPlan(Program::Quick, 0, steps, 128));
}

void test_history_lookup() {
    CommandHistory<4> history;
    float mm = 0;
    TEST_ASSERT_FALSE(history.lookup(10, mm));
    history.push(10, 1.0f);
    history.push(11, 2.0f);
    history.push(12, 3.0f);
    TEST_ASSERT_TRUE(history.lookup(11, mm));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, mm);
    TEST_ASSERT_TRUE(history.lookup(50, mm));
    TEST_ASSERT_EQUAL_FLOAT(3.0f, mm);
    TEST_ASSERT_FALSE(history.lookup(9, mm));
    history.push(13, 4.0f);
    history.push(14, 5.0f);  // 10 dropped
    TEST_ASSERT_FALSE(history.lookup(10, mm));
    // Across the millisecond wrap.
    CommandHistory<4> wrap;
    wrap.push(0xFFFFFFF0U, 1.0f);
    wrap.push(5, 2.0f);
    TEST_ASSERT_TRUE(wrap.lookup(2, mm));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, mm);
    TEST_ASSERT_TRUE(wrap.lookup(6, mm));
    TEST_ASSERT_EQUAL_FLOAT(2.0f, mm);
}

void test_recorder() {
    Recorder r;
    TEST_ASSERT_EQUAL(0, r.samples());
    r.add(0, 0);
    r.add(10, 8);       // lag 2
    r.add(100, 103);    // past the deep end by 3, lag -3
    r.add(10, 9, 1.5f); // lag 1
    r.add(NAN, 1);      // ignored
    TEST_ASSERT_EQUAL(4, r.samples());
    TEST_ASSERT_EQUAL_FLOAT(3.0f, r.maxLagMm());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, std::sqrt((0 + 4 + 9 + 1) / 4.0f), r.rmsLagMm());
    TEST_ASSERT_EQUAL_FLOAT(3.0f, r.deepEndErrorMm());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, r.shallowEndErrorMm());
    TEST_ASSERT_EQUAL_FLOAT(1.5f, r.peakAmps());
    Recorder shortfall;
    shortfall.add(10, 12);
    shortfall.add(100, 90);
    TEST_ASSERT_EQUAL_FLOAT(-10.0f, shortfall.deepEndErrorMm());
    TEST_ASSERT_EQUAL_FLOAT(-2.0f, shortfall.shallowEndErrorMm());
}

void test_excursion_and_knob() {
    TEST_ASSERT_FALSE(excursion(50, 20, 80, 10));
    TEST_ASSERT_FALSE(excursion(89, 20, 80, 10));
    TEST_ASSERT_TRUE(excursion(91, 20, 80, 10));
    TEST_ASSERT_TRUE(excursion(9, 20, 80, 10));
    TEST_ASSERT_FALSE(excursion(NAN, 20, 80, 10));
    TEST_ASSERT_EQUAL_FLOAT(25.0f, scaledSpeed(50, 50));
    TEST_ASSERT_EQUAL_FLOAT(50.0f, scaledSpeed(50, 150));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, scaledSpeed(50, -1));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_register_meaning);
    RUN_TEST(test_allowed_range);
    RUN_TEST(test_ramp_in_carriage_units);
    RUN_TEST(test_overshoot_bound);
    RUN_TEST(test_plans);
    RUN_TEST(test_history_lookup);
    RUN_TEST(test_recorder);
    RUN_TEST(test_excursion_and_knob);
    return UNITY_END();
}
