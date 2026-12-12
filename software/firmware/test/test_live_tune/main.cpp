#include <unity.h>

#include "live_tune_logic.h"

using namespace live_tune;
using drive_tuning::positionGainRegister;
using drive_tuning::speedGainRegister;
using drive_tuning::speedIntegralRegister;

void setUp() {}
void tearDown() {}

void test_only_the_three_gains_are_live() {
    TEST_ASSERT_TRUE(liveRegister(positionGainRegister));
    TEST_ASSERT_TRUE(liveRegister(speedGainRegister));
    TEST_ASSERT_TRUE(liveRegister(speedIntegralRegister));
    TEST_ASSERT_FALSE(liveRegister(drive_tuning::accelerationRegister));
    TEST_ASSERT_FALSE(liveRegister(drive_tuning::outputCapRegister));
    TEST_ASSERT_EQUAL_UINT16(600, stepToward(drive_tuning::outputCapRegister, 600, 100, 600));
}

void test_a_big_change_is_split_into_steps_of_at_most_one_and_a_half() {
    // 3000 -> 240 (Stiffness 0 on the bench drive): 2000, 1334, 890, ...
    uint16_t held = 3000;
    int writes = 0;
    while (held != 240 && writes < 20) {
        const uint16_t next = stepToward(positionGainRegister, held, 240, 3000);
        TEST_ASSERT_TRUE(next < held);
        TEST_ASSERT_TRUE(next * maxRatio + 2 >= held);
        TEST_ASSERT_EQUAL(0, next % 2);  // own parity (3000 even)
        held = next;
        ++writes;
    }
    TEST_ASSERT_EQUAL_UINT16(240, held);
    TEST_ASSERT_TRUE(writes >= 6 && writes <= 8);
    // And back up.
    const uint16_t up = stepToward(positionGainRegister, 240, 3000, 3000);
    TEST_ASSERT_TRUE(up > 240 && up <= 360);
}

void test_targets_are_clamped_and_keep_parity() {
    // An odd own 0x05 stays odd; under the layer's floor it stops at 101.
    uint16_t held = 3001;
    for (int i = 0; i < 20; ++i) held = stepToward(speedGainRegister, held, 1, 3001);
    TEST_ASSERT_EQUAL_UINT16(101, held);
    // 0x07 up past the top stops at the range's end with its parity.
    held = 3000;
    for (int i = 0; i < 20; ++i) held = stepToward(positionGainRegister, held, 99999, 3000);
    TEST_ASSERT_EQUAL_UINT16(30000, held);
    // 0x06 10 -> 2000 ms in steps.
    held = 10;
    int writes = 0;
    while (held != 2000 && writes < 30) {
        held = stepToward(speedIntegralRegister, held, 2000, 10);
        ++writes;
    }
    TEST_ASSERT_EQUAL_UINT16(2000, held);
}

void test_small_changes_still_move() {
    TEST_ASSERT_EQUAL_UINT16(3, stepToward(speedIntegralRegister, 2, 3, 10));
    TEST_ASSERT_EQUAL_UINT16(3002, stepToward(positionGainRegister, 3000, 3002, 3000));
    // 3001 is not a value with the own parity: nothing to write.
    TEST_ASSERT_EQUAL_UINT16(3000, stepToward(positionGainRegister, 3000, 3001, 3000));
    TEST_ASSERT_EQUAL_UINT16(3000, stepToward(positionGainRegister, 3000, 3000, 3000));
}

void test_the_jump_meter_ignores_steady_jitter_and_sees_a_jump() {
    JumpMeter m;
    uint32_t t = 0;
    // Steady stroke: the error moves 0.3 mm between readings.
    float e = 0;
    for (int i = 0; i < 50; ++i) {
        e = (i % 2) ? 0.3f : 0.0f;
        m.sample(e, t += 10);
    }
    m.wrote(t);
    for (int i = 0; i < 25; ++i) {
        e = (i % 2) ? 0.3f : 0.0f;
        m.sample(e, t += 10);
    }
    TEST_ASSERT_TRUE(m.done());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.jumpMm());
    TEST_ASSERT_FALSE(m.stops());
    // A write that makes the carriage jump 3 mm.
    m.clearDone();
    m.wrote(t);
    m.sample(3.3f, t += 10);
    for (int i = 0; i < 25; ++i) m.sample(3.3f, t += 10);
    TEST_ASSERT_TRUE(m.done());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 3.0f, m.jumpMm());
    TEST_ASSERT_TRUE(m.stops());
}

void test_a_smaller_ratio_takes_more_steps() {
    uint16_t held = 3000;
    int writes = 0;
    while (held != 1050 && writes < 30) {
        const uint16_t next = stepToward(positionGainRegister, held, 1050, 3000, 1.25f);
        TEST_ASSERT_TRUE(next * 1.25f + 2 >= held);
        held = next;
        ++writes;
    }
    TEST_ASSERT_EQUAL_UINT16(1050, held);
    TEST_ASSERT_TRUE(writes >= 5 && writes <= 6);
    // The ratio is clamped: 1.0 would never move.
    TEST_ASSERT_TRUE(stepToward(positionGainRegister, 3000, 1050, 3000, 1.0f) < 3000);
    TEST_ASSERT_EQUAL_FLOAT(maxRatio, clampRatio(9.0f));
}

void test_writes_wait_for_a_turn_round_by_default() {
    Settings s;
    TEST_ASSERT_TRUE(s.atTurns);
    TEST_ASSERT_FALSE(mayWrite(s, false));
    TEST_ASSERT_TRUE(mayWrite(s, true));
    s.atTurns = false;
    TEST_ASSERT_TRUE(mayWrite(s, false));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, clampTrip(0.1f));
    TEST_ASSERT_EQUAL_FLOAT(20.0f, clampTrip(50.0f));
    TEST_ASSERT_EQUAL_UINT32(0, clampDwell(-5));
    TEST_ASSERT_EQUAL_UINT32(2000, clampDwell(5000));
}

void test_the_trip_threshold_is_the_callers() {
    JumpMeter m;
    uint32_t t = 0;
    for (int i = 0; i < 20; ++i) m.sample(0.0f, t += 10);
    m.wrote(t);
    for (int i = 0; i < 25; ++i) m.sample(1.5f, t += 10);
    TEST_ASSERT_TRUE(m.done());
    TEST_ASSERT_FALSE(m.stops());
    TEST_ASSERT_FALSE(m.stops(3.0f));
    TEST_ASSERT_TRUE(m.stops(1.0f));
}

void test_knob_mapping() {
    TEST_ASSERT_EQUAL(100, valueToKnob(positionGainRegister, 3000, 3000));
    TEST_ASSERT_EQUAL(8, valueToKnob(positionGainRegister, 240, 3000));
    TEST_ASSERT_EQUAL(240, knobToValue(positionGainRegister, 8, 3000));
    TEST_ASSERT_EQUAL(1, knobRange(speedGainRegister).minimum);
    TEST_ASSERT_EQUAL(400, knobRange(speedGainRegister).maximum);
    TEST_ASSERT_EQUAL(2000, knobRange(speedIntegralRegister).maximum);
    TEST_ASSERT_EQUAL(10, valueToKnob(speedIntegralRegister, 10, 10));
    TEST_ASSERT_EQUAL(500, knobToValue(speedIntegralRegister, 500, 10));
    TEST_ASSERT_EQUAL_FLOAT(250.0f, clampSpeed(900));
    TEST_ASSERT_EQUAL_FLOAT(10.0f, clampSpeed(1));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_three_gains_are_live);
    RUN_TEST(test_a_big_change_is_split_into_steps_of_at_most_one_and_a_half);
    RUN_TEST(test_targets_are_clamped_and_keep_parity);
    RUN_TEST(test_small_changes_still_move);
    RUN_TEST(test_the_jump_meter_ignores_steady_jitter_and_sees_a_jump);
    RUN_TEST(test_knob_mapping);
    RUN_TEST(test_a_smaller_ratio_takes_more_steps);
    RUN_TEST(test_writes_wait_for_a_turn_round_by_default);
    RUN_TEST(test_the_trip_threshold_is_the_callers);
    return UNITY_END();
}
