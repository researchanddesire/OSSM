#include <unity.h>

#include <cstdint>

#include "drive_cap_logic.h"
#include "drive_tuning_logic.h"
#include "stiffness_logic.h"

void setUp() {}
void tearDown() {}

using namespace stiffness;

namespace {
// A plausible set of the drive's own values: 0x07 odd (alarm polarity),
// 0x05 even (STEP edge), 0x06 in ms.
Gains stock() {
    Gains own;
    own.position = 2001;
    own.speed = 300;
    own.integral = 40;
    return own;
}
}  // namespace

void test_percent_is_clamped_and_rounded() {
    TEST_ASSERT_EQUAL(0, clampPercent(-5));
    TEST_ASSERT_EQUAL(100, clampPercent(140));
    TEST_ASSERT_EQUAL(43, clampPercent(42.6f));
    TEST_ASSERT_EQUAL(defaultPercent, clampPercent(NAN));
}

void test_the_table_is_sorted_and_ends_at_the_drives_own() {
    TEST_ASSERT_EQUAL(0, table[0].percent);
    TEST_ASSERT_EQUAL(100, table[tableSize - 1].percent);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, table[tableSize - 1].positionShare);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, table[tableSize - 1].speedShare);
    TEST_ASSERT_EQUAL_UINT16(0, table[tableSize - 1].integralMs);
    for (size_t i = 1; i < tableSize; ++i) {
        TEST_ASSERT_TRUE(table[i].percent > table[i - 1].percent);
        // Softer rows are never stiffer than the row above them.
        TEST_ASSERT_TRUE(table[i].positionShare >= table[i - 1].positionShare);
        TEST_ASSERT_TRUE(table[i].speedShare >= table[i - 1].speedShare);
    }
}

void test_one_hundred_is_exactly_the_drives_own_values() {
    const Gains own = stock();
    TEST_ASSERT_TRUE(gainsFor(100, own) == own);
    uint16_t order[3];
    TEST_ASSERT_EQUAL(0, writeOrder(own, gainsFor(100, own), order));
}

void test_lower_settings_are_softer_and_monotonic() {
    const Gains own = stock();
    Gains last = gainsFor(100, own);
    for (int p = 99; p >= 0; --p) {
        const Gains g = gainsFor(p, own);
        TEST_ASSERT_TRUE(g.position <= last.position + 2);  // parity may add one step
        TEST_ASSERT_TRUE(g.speed <= last.speed + 2);
        TEST_ASSERT_TRUE(g.integral >= last.integral);
        // Never firmer than the drive's own.
        TEST_ASSERT_TRUE(g.position <= own.position);
        TEST_ASSERT_TRUE(g.speed <= own.speed);
        TEST_ASSERT_TRUE(g.integral >= own.integral);
        last = g;
    }
    const Gains soft = gainsFor(0, own);
    TEST_ASSERT_EQUAL_UINT16(2000, soft.integral);
    TEST_ASSERT_TRUE(soft.position < own.position / 2);
}

void test_gains_keep_parity_and_stay_in_range() {
    const Gains own = stock();
    for (int p = 0; p <= 100; ++p) {
        const Gains g = gainsFor(p, own);
        TEST_ASSERT_EQUAL(own.position % 2, g.position % 2);
        TEST_ASSERT_EQUAL(own.speed % 2, g.speed % 2);
        // The UART owner would send every one of them.
        TEST_ASSERT_TRUE(drive_tuning::writable(drive_tuning::positionGainRegister, g.position, own.position));
        TEST_ASSERT_TRUE(drive_tuning::writable(drive_tuning::speedGainRegister, g.speed, own.speed));
        TEST_ASSERT_TRUE(drive_tuning::writable(drive_tuning::speedIntegralRegister, g.integral, own.integral));
    }
}

void test_floors_hold_whatever_the_table_says() {
    const Gains own = stock();
    const Gains soft = gainsFor(0, own);
    TEST_ASSERT_TRUE(soft.position + 2 >= static_cast<uint16_t>(own.position * minimumPositionShare));
    TEST_ASSERT_TRUE(soft.speed + 2 >= static_cast<uint16_t>(own.speed * minimumSpeedShare));
}

void test_a_low_own_gain_is_clamped_to_the_layers_range() {
    Gains own = stock();
    own.position = 101;  // 35 % of it is under 0x07's minimum of 60
    own.speed = 100;     // the layer's minimum
    const Gains soft = gainsFor(0, own);
    TEST_ASSERT_TRUE(soft.position >= 60);
    TEST_ASSERT_EQUAL(1, soft.position % 2);
    TEST_ASSERT_EQUAL_UINT16(100, soft.speed);
}

void test_a_long_own_integral_is_never_shortened() {
    Gains own = stock();
    own.integral = 1500;
    TEST_ASSERT_EQUAL_UINT16(1500, gainsFor(75, own).integral);
    TEST_ASSERT_EQUAL_UINT16(1500, gainsFor(50, own).integral);
    TEST_ASSERT_EQUAL_UINT16(2000, gainsFor(0, own).integral);
}

void test_unusable_own_values_give_nothing_to_write() {
    Gains own = stock();
    own.speed = 0;
    TEST_ASSERT_FALSE(gainsFor(30, own).known());
    own = stock();
    own.integral = 0;
    TEST_ASSERT_FALSE(gainsFor(30, own).known());
}

void test_softening_writes_the_outer_loop_first() {
    const Gains own = stock();
    const Gains soft = gainsFor(20, own);
    uint16_t order[3];
    TEST_ASSERT_EQUAL(3, writeOrder(own, soft, order));
    TEST_ASSERT_EQUAL_UINT16(0x07, order[0]);
    TEST_ASSERT_EQUAL_UINT16(0x05, order[1]);
    TEST_ASSERT_EQUAL_UINT16(0x06, order[2]);
    // Back to firm: the inner loop first.
    TEST_ASSERT_EQUAL(3, writeOrder(soft, own, order));
    TEST_ASSERT_EQUAL_UINT16(0x06, order[0]);
    TEST_ASSERT_EQUAL_UINT16(0x05, order[1]);
    TEST_ASSERT_EQUAL_UINT16(0x07, order[2]);
}

void test_unchanged_registers_are_not_written() {
    Gains a = stock();
    Gains b = a;
    b.integral = 400;
    uint16_t order[3];
    TEST_ASSERT_EQUAL(1, writeOrder(a, b, order));
    TEST_ASSERT_EQUAL_UINT16(0x06, order[0]);
    TEST_ASSERT_EQUAL_UINT16(400, valueOf(b, order[0]));
}

void test_the_session_never_records_the_cap_or_the_ramp() {
    const uint8_t mask = sessionMask();
    TEST_ASSERT_TRUE(mask & (1u << drive_tuning::indexOf(0x05)));
    TEST_ASSERT_TRUE(mask & (1u << drive_tuning::indexOf(0x06)));
    TEST_ASSERT_TRUE(mask & (1u << drive_tuning::indexOf(0x07)));
    TEST_ASSERT_FALSE(mask & (1u << drive_tuning::indexOf(0x18)));
    TEST_ASSERT_FALSE(mask & (1u << drive_tuning::indexOf(0x03)));
}

void test_lag_scale_follows_the_position_gain() {
    const Gains own = stock();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, lagScale(own, own));
    Gains half = own;
    half.position = 1001;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, lagScale(half, own));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, lagScale(Gains{}, own));
    // 1 mm at 65 mm/s (measured) at the drive's own gains, twice at half.
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1.1f, expectedLagMm(65, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 2.2f, expectedLagMm(65, 2.0f));
}

// The Force Limit's hold detection must not take a softer free carriage for
// a held one: at the softest setting a free carriage at 200 mm/s trails by
// about 3x the stock lag, over the stock allowance but under the scaled one.
void test_a_soft_free_carriage_is_not_taken_for_held() {
    const Gains own = stock();
    const float scale = lagScale(gainsFor(0, own), own);
    TEST_ASSERT_TRUE(scale > 2.5f);
    const float speed = 200;
    const float lag = expectedLagMm(speed, scale);
    drive_cap::PressDetector stockDetector;
    drive_cap::PressTuning scaled;
    scaled.lagSecondsOfSpeed *= scale;
    drive_cap::PressDetector softDetector(scaled);
    // The carriage moves slowly at a turn-round while trailing: the worst case.
    for (uint32_t i = 1; i <= 4; ++i) {
        stockDetector.sample(i, lag, speed, 0.0f, 0.0f);
        softDetector.sample(i, lag, speed, 0.0f, 0.0f);
    }
    TEST_ASSERT_TRUE(stockDetector.pressing());   // the false hold, unscaled
    TEST_ASSERT_FALSE(softDetector.pressing());
}

void test_the_controller_scales_its_hold_allowance() {
    drive_cap::Controller controller;
    TEST_ASSERT_EQUAL_FLOAT(1.0f, controller.lagScale());
    controller.setLagScale(2.5f);
    TEST_ASSERT_EQUAL_FLOAT(2.5f, controller.lagScale());
    controller.setLagScale(0.5f);  // never tighter than stock
    TEST_ASSERT_EQUAL_FLOAT(1.0f, controller.lagScale());
    controller.setLagScale(NAN);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, controller.lagScale());
}

void test_rest_needs_the_carriage_still_for_a_while() {
    RestDetector rest;
    TEST_ASSERT_FALSE(rest.atRest());
    rest.sample(1000, 0);
    TEST_ASSERT_FALSE(rest.atRest());
    rest.sample(1001, RestDetector::restMs - 1);  // jitter within tolerance
    TEST_ASSERT_FALSE(rest.atRest());
    rest.sample(1002, RestDetector::restMs);
    TEST_ASSERT_TRUE(rest.atRest());
    // It moves: the wait starts over.
    rest.sample(1100, RestDetector::restMs + 10);
    TEST_ASSERT_FALSE(rest.atRest());
    rest.sample(1100, 2 * RestDetector::restMs + 10);
    TEST_ASSERT_TRUE(rest.atRest());
    // A turn-round of a stroke is too short.
    RestDetector turn;
    turn.sample(0, 0);
    turn.sample(0, 80);
    turn.sample(50, 90);
    TEST_ASSERT_FALSE(turn.atRest());
}

void test_changes_wait_for_rest_until_live_writes_are_known_safe() {
    TEST_ASSERT_FALSE(liveWritesKnownSafe);
    TEST_ASSERT_FALSE(mayWrite(false, false));
    TEST_ASSERT_TRUE(mayWrite(false, true));
    TEST_ASSERT_TRUE(mayWrite(true, false));
}

void test_gain_share_for_the_force_reading() {
    TEST_ASSERT_EQUAL_FLOAT(0.5f, stiffness::gainShare(500, 1000));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, stiffness::gainShare(1000, 1000));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, stiffness::gainShare(1200, 1000));  // never firmer than own
    TEST_ASSERT_EQUAL_FLOAT(1.0f, stiffness::gainShare(0, 1000));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, stiffness::gainShare(500, 0));
}

void test_a_turn_round_is_a_stop_or_a_reversal_taken_once() {
    TurnDetector t;
    for (int32_t p = 0; p < 100; p += 10) t.sample(p, true);
    TEST_ASSERT_FALSE(t.take());
    t.sample(100, false);
    t.sample(100, false);
    TEST_ASSERT_TRUE(t.take());
    TEST_ASSERT_FALSE(t.take());
    for (int32_t p = 90; p > 0; p -= 10) t.sample(p, true);
    TEST_ASSERT_FALSE(t.take());
    t.sample(20, true);  // 10 -> 20: reversed
    TEST_ASSERT_TRUE(t.take());
    t.sample(20, true);
    t.sample(20, true);
    TEST_ASSERT_FALSE(t.take());
}

void test_a_turn_round_writes_one_step_in_write_order() {
    Gains own{3000, 3000, 10};
    Gains want = gainsFor(0, own);
    Gains applied = own;
    uint16_t reg = 0, value = 0;
    TEST_ASSERT_TRUE(turnStep(applied, want, own, reg, value));
    TEST_ASSERT_EQUAL_HEX16(drive_tuning::positionGainRegister, reg);
    TEST_ASSERT_EQUAL_UINT16(2400, value);
    int turns = 0;
    while (turnStep(applied, want, own, reg, value) && turns < 100) {
        if (reg == drive_tuning::positionGainRegister) applied.position = value;
        else if (reg == drive_tuning::speedGainRegister) applied.speed = value;
        else applied.integral = value;
        ++turns;
    }
    TEST_ASSERT_TRUE(applied == want);
    TEST_ASSERT_TRUE(turns > 20 && turns < 60);
    TEST_ASSERT_FALSE(turnStep(want, want, own, reg, value));
    TEST_ASSERT_TRUE(turnWritesKnownSafe);
    TEST_ASSERT_FALSE(liveWritesKnownSafe);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_gain_share_for_the_force_reading);
    RUN_TEST(test_percent_is_clamped_and_rounded);
    RUN_TEST(test_the_table_is_sorted_and_ends_at_the_drives_own);
    RUN_TEST(test_one_hundred_is_exactly_the_drives_own_values);
    RUN_TEST(test_lower_settings_are_softer_and_monotonic);
    RUN_TEST(test_gains_keep_parity_and_stay_in_range);
    RUN_TEST(test_floors_hold_whatever_the_table_says);
    RUN_TEST(test_a_low_own_gain_is_clamped_to_the_layers_range);
    RUN_TEST(test_a_long_own_integral_is_never_shortened);
    RUN_TEST(test_unusable_own_values_give_nothing_to_write);
    RUN_TEST(test_softening_writes_the_outer_loop_first);
    RUN_TEST(test_unchanged_registers_are_not_written);
    RUN_TEST(test_the_session_never_records_the_cap_or_the_ramp);
    RUN_TEST(test_lag_scale_follows_the_position_gain);
    RUN_TEST(test_a_soft_free_carriage_is_not_taken_for_held);
    RUN_TEST(test_the_controller_scales_its_hold_allowance);
    RUN_TEST(test_rest_needs_the_carriage_still_for_a_while);
    RUN_TEST(test_changes_wait_for_rest_until_live_writes_are_known_safe);
    RUN_TEST(test_a_turn_round_is_a_stop_or_a_reversal_taken_once);
    RUN_TEST(test_a_turn_round_writes_one_step_in_write_order);
    return UNITY_END();
}
