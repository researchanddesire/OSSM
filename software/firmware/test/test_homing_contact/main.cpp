#include <unity.h>

#include <cmath>

#include "homing_contact_logic.h"

using homing_contact::FreeTravelPeak;
using homing_contact::LevelAtRest;
using homing_contact::Look;
using homing_contact::PushOnBoard;
using homing_contact::ReadingWatch;
using homing_contact::RestingSupply;
using homing_contact::Supply;
using homing_contact::Verdict;
using homing_contact::WeakPush;

void setUp() {}
void tearDown() {}

namespace {

Look reading(uint32_t sequence, uint16_t alarm = 0, uint32_t ageMs = 5) {
    Look look;
    look.available = true;
    look.sequence = sequence;
    look.alarm = alarm;
    look.ageMs = ageMs;
    return look;
}

Look none() { return Look{}; }

void expect(Verdict expected, Verdict actual, int line) {
    UNITY_TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(actual), line, nullptr);
}
#define EXPECT(expected, actual) expect(expected, actual, __LINE__)

}  // namespace

// ------------------------------------------------- the board's own sensor

void test_a_carriage_that_runs_free_leaves_the_level_alone() {
    LevelAtRest rest(3.1f);
    for (int i = 0; i < 5000; ++i) TEST_ASSERT_FALSE(rest.update(i % 2 ? 3.8f : 2.4f));
    TEST_ASSERT_EQUAL_FLOAT(3.1f, rest.level());
}

// The level never goes up: a stop would hide behind it.
void test_a_stop_leaves_the_level_alone() {
    LevelAtRest rest(45.0f);
    for (int i = 0; i < 5000; ++i) TEST_ASSERT_FALSE(rest.update(85.0f));
    TEST_ASSERT_EQUAL_FLOAT(45.0f, rest.level());
}

void test_the_level_goes_down_with_a_carriage_that_gets_free() {
    LevelAtRest rest(85.0f);
    int first = 0, last = 0;
    for (int i = 1; i <= 5000; ++i) {
        if (!rest.update(45.0f)) continue;
        if (first == 0) first = i;
        last = i;
    }
    // The board reads its sensor every millisecond.
    TEST_ASSERT_LESS_THAN(10, first);
    TEST_ASSERT_LESS_THAN(250, last);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 45.0f, rest.level());
    TEST_ASSERT_GREATER_OR_EQUAL_FLOAT(45.0f, rest.level());
}

// One bad conversion is no carriage that got free.
void test_a_single_low_reading_leaves_the_level_alone() {
    LevelAtRest rest(46.0f);
    for (int i = 0; i < 5000; ++i) TEST_ASSERT_FALSE(rest.update(i % 64 ? 46.0f : 0.0f));
    TEST_ASSERT_EQUAL_FLOAT(46.0f, rest.level());
}

// The motor presses on until this shows, 0.025 mm further each millisecond.
void test_a_stop_shows_within_three_readings() {
    PushOnBoard push;
    for (int i = 0; i < 100; ++i) TEST_ASSERT_LESS_THAN_FLOAT(1.0f, push.update(0.5f));
    push.update(7.0f);
    push.update(9.0f);
    TEST_ASSERT_GREATER_THAN_FLOAT(6.0f, push.update(11.0f));
}

// However high: 100 percent is all the sensor can show.
void test_a_spike_of_two_readings_is_no_stop() {
    PushOnBoard push;
    for (int i = 0; i < 100; ++i)
        TEST_ASSERT_LESS_THAN_FLOAT(1.0f, push.update(i == 50 || i == 51 ? 100.0f : 0.5f));
}

void test_a_pass_begins_without_a_push() {
    PushOnBoard push;
    TEST_ASSERT_EQUAL_FLOAT(0.0f, push.update(100.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, push.update(100.0f));
}

// ------------------------------------------------- a push below the limit

namespace {
// A seek at 25 mm/s, read every millisecond, that shows `percent` from `fromMm`
// to `toMm` and runs free (0.6) elsewhere.
void seek(WeakPush &push, float fromMm, float toMm, float percent, float endMm = -500) {
    for (int ms = 0; ms * -0.025f > endMm; ++ms) {
        const float mm = ms * -0.025f;
        push.update(mm, mm <= fromMm && mm >= toMm ? percent : 0.6f);
    }
}
}  // namespace

void test_a_weak_push_that_goes_on_is_seen() {
    WeakPush push;
    TEST_ASSERT_FALSE(push.seen());
    seek(push, -172, -500, 4.07f);
    TEST_ASSERT_TRUE(push.seen());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -172, push.fromMm());
    TEST_ASSERT_EQUAL_FLOAT(4.07f, push.highest());
}

void test_a_push_takes_ten_millimetres_to_be_seen() {
    WeakPush push;
    seek(push, -172, -500, 4.07f, -181.9f);
    TEST_ASSERT_TRUE(push.pushing());
    TEST_ASSERT_FALSE(push.seen());
    push.update(-182.1f, 4.07f);
    TEST_ASSERT_TRUE(push.seen());
}

void test_a_stiff_spot_is_no_weak_push() {
    WeakPush push;
    seek(push, -60, -69, 5.0f);
    TEST_ASSERT_FALSE(push.seen());
    TEST_ASSERT_FALSE(push.pushing());
}

// Free travel draws up to 1.5 percent, and more on a stiff rail.
void test_free_travel_is_no_weak_push() {
    for (const float percent : {1.5f, 2.9f}) {
        WeakPush push;
        seek(push, 0, -500, percent);
        TEST_ASSERT_FALSE(push.seen());
    }
}

// Such a push may have begun long before it got over the limit.
void test_a_push_just_over_the_limit_is_not_taken() {
    WeakPush push;
    seek(push, -172, -500, 3.2f);
    TEST_ASSERT_FALSE(push.seen());
}

// Noise takes a reading below the limit now and then.
void test_a_push_with_gaps_is_one_push() {
    WeakPush push;
    for (int ms = 0; ms < 2000; ++ms) push.update(-172 - ms * 0.025f, ms % 30 < 20 ? 4.07f : 2.6f);
    TEST_ASSERT_TRUE(push.seen());
    TEST_ASSERT_EQUAL_FLOAT(-172, push.fromMm());
}

// The servo lets go behind the stop and presses again. The place of the second
// push says nothing.
void test_only_the_first_weak_push_counts() {
    WeakPush push;
    seek(push, -172, -220, 4.07f);
    for (float mm = -220; mm > -500; mm -= 0.025f) push.update(mm, mm > -300 ? 0.2f : 5.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, -172, push.fromMm());
}

void test_a_second_pass_goes_the_other_way() {
    WeakPush push;
    for (float mm = 0; mm < 200; mm += 0.025f) push.update(mm, mm >= 173 ? 4.07f : 0.6f);
    TEST_ASSERT_TRUE(push.seen());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 173, push.fromMm());
}

void test_a_board_without_that_sensor_has_no_weak_push() {
    WeakPush push;
    seek(push, 0, -500, NAN);
    TEST_ASSERT_FALSE(push.seen());
}

void test_a_carriage_that_came_free_shows_it() {
    TEST_ASSERT_TRUE(WeakPush::freeAgain(-0.4f));
    TEST_ASSERT_TRUE(WeakPush::freeAgain(0.6f));
    TEST_ASSERT_FALSE(WeakPush::freeAgain(4.07f));
    TEST_ASSERT_FALSE(WeakPush::freeAgain(4.07f / 2));
    TEST_ASSERT_FALSE(WeakPush::freeAgain(3.5f / 2));
    TEST_ASSERT_FALSE(WeakPush::freeAgain(NAN));
}

// ------------------------------------------------- the servo's readings

void test_a_fresh_reading_is_good() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1), 1000));
    EXPECT(Verdict::Good, watch.look(reading(1, 0, 100), 1095));
}

void test_a_home_goes_on_for_300_ms_without_a_reading() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1), 1000));
    // Too old says as little as none at all.
    EXPECT(Verdict::Wait, watch.look(reading(1, 0, 101), 1101));
    EXPECT(Verdict::Wait, watch.look(none(), 1250));
    EXPECT(Verdict::Wait, watch.look(reading(1, 0, 400), 1400));
    EXPECT(Verdict::Lost, watch.look(reading(1, 0, 401), 1401));
}

void test_one_reading_starts_the_wait_over() {
    ReadingWatch watch;
    EXPECT(Verdict::Wait, watch.look(none(), 0));
    EXPECT(Verdict::Wait, watch.look(none(), 299));
    EXPECT(Verdict::Good, watch.look(reading(7), 299));
    EXPECT(Verdict::Wait, watch.look(none(), 310));
    EXPECT(Verdict::Wait, watch.look(none(), 609));
    EXPECT(Verdict::Lost, watch.look(none(), 610));
}

void test_the_wait_survives_the_clock_running_over() {
    ReadingWatch watch;
    EXPECT(Verdict::Wait, watch.look(none(), 0xFFFFFFF0U));
    EXPECT(Verdict::Wait, watch.look(none(), 0x00000010U));
    EXPECT(Verdict::Lost, watch.look(none(), 0xFFFFFFF0U + 300U));
}

void test_an_alarm_ends_the_home_at_its_second_reading() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1), 0));
    EXPECT(Verdict::Good, watch.look(reading(2, 0x12), 20));
    // The same reading, seen again a millisecond later, is still the first.
    EXPECT(Verdict::Good, watch.look(reading(2, 0x12), 21));
    EXPECT(Verdict::Good, watch.look(reading(2, 0x12), 39));
    EXPECT(Verdict::Alarm, watch.look(reading(3, 0x12), 40));
    TEST_ASSERT_EQUAL_HEX16(0x12, watch.alarm());
}

void test_a_single_alarm_word_does_not_end_the_home() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1, 0x15), 0));
    EXPECT(Verdict::Good, watch.look(reading(2), 20));
    EXPECT(Verdict::Good, watch.look(reading(3, 0x15), 40));
    EXPECT(Verdict::Good, watch.look(reading(4), 60));
}

void test_a_lost_reply_between_two_alarms_does_not_hide_them() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1, 0x12), 0));
    EXPECT(Verdict::Wait, watch.look(none(), 150));
    EXPECT(Verdict::Alarm, watch.look(reading(3, 0x12), 200));
}

void test_two_different_alarms_in_a_row_count_as_well() {
    ReadingWatch watch;
    EXPECT(Verdict::Good, watch.look(reading(1, 0x15), 0));
    EXPECT(Verdict::Alarm, watch.look(reading(2, 0x12), 20));
    TEST_ASSERT_EQUAL_HEX16(0x12, watch.alarm());
}

void test_the_battery_warning_is_no_alarm() {
    ReadingWatch watch;
    for (uint32_t i = 1; i < 10; ++i)
        EXPECT(Verdict::Good, watch.look(reading(i, homing_contact::batteryWarning), 20 * i));
}

// ------------------------------------------------- touches

void test_a_customers_machine_touches_twice() {
    TEST_ASSERT_EQUAL(2, homing_contact::touches(false, false, false).perStop);
    // One restart without the HAT, from the Error page: still a customer's.
    TEST_ASSERT_EQUAL(2, homing_contact::touches(false, true, true).perStop);
}

void test_a_bench_touches_once() {
    TEST_ASSERT_EQUAL(1, homing_contact::touches(true, false, false).perStop);
    TEST_ASSERT_EQUAL(1, homing_contact::touches(false, true, false).perStop);
    TEST_ASSERT_EQUAL(1, homing_contact::touches(true, true, true).perStop);
    TEST_ASSERT_EQUAL_STRING("shared-bus", homing_contact::touches(true, true, false).why);
    TEST_ASSERT_EQUAL_STRING("hat-off", homing_contact::touches(false, true, false).why);
}

// ------------------------------------------------- supply

void expectSupply(Supply expected, Supply actual, int line) {
    UNITY_TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(actual), line, nullptr);
}
#define EXPECT_SUPPLY(expected, actual) expectSupply(expected, actual, __LINE__)

void test_a_supply_that_sagged_for_a_moment_is_good_again() {
    RestingSupply supply;
    EXPECT_SUPPLY(Supply::Wait, supply.look(15.6f, 5000));
    EXPECT_SUPPLY(Supply::Wait, supply.look(17.9f, 5400));
    EXPECT_SUPPLY(Supply::Good, supply.look(18.0f, 5450));
    // The next dip gets the whole time again.
    EXPECT_SUPPLY(Supply::Wait, supply.look(16.0f, 6900));
    EXPECT_SUPPLY(Supply::Wait, supply.look(16.0f, 7899));
    EXPECT_SUPPLY(Supply::TooWeak, supply.look(16.0f, 7900));
}

void test_a_12_volt_supply_is_refused() {
    RestingSupply supply;
    EXPECT_SUPPLY(Supply::Wait, supply.look(12.1f, 0));
    EXPECT_SUPPLY(Supply::TooWeak, supply.look(12.1f, 1000));
}

void test_a_supply_that_cannot_be_read_is_not_good() {
    RestingSupply supply;
    EXPECT_SUPPLY(Supply::Wait, supply.look(NAN, 0));
    EXPECT_SUPPLY(Supply::TooWeak, supply.look(NAN, 1000));
}

// The board's own reading of the supply, 40 times what its pin sees.
void test_only_a_divider_on_a_supply_reads_a_supply() {
    using motor_supply::boardReading;
    TEST_ASSERT_EQUAL_FLOAT(24.1f, boardReading(24.1f));
    TEST_ASSERT_EQUAL_FLOAT(4.6f, boardReading(4.6f));    // a USB port alone
    TEST_ASSERT_EQUAL_FLOAT(36.0f, boardReading(36.0f));
    // Rev 1 has the servo's alarm line on that pin: 3.3 V, or nothing.
    TEST_ASSERT_TRUE(std::isnan(boardReading(40 * 3.1f)));
    TEST_ASSERT_TRUE(std::isnan(boardReading(0.0f)));
    TEST_ASSERT_TRUE(std::isnan(boardReading(40 * 0.05f)));
}

// ------------------------------------------------- free travel

void test_free_travel_leaves_the_contact_out() {
    FreeTravelPeak peak;
    TEST_ASSERT_TRUE(std::isnan(peak.value()));
    // 100 mm of free travel with one spike, then the climb on the stop over
    // the last millimetre.
    for (float mm = 0; mm < 100; mm += 0.05f)
        peak.update(-mm, mm > 40 && mm < 40.1f ? 1.7f : 0.4f);
    for (float mm = 100; mm < 101; mm += 0.05f) peak.update(-mm, (mm - 100) * 8.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.7f, peak.value());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 8.0f, peak.highest());
}

void test_free_travel_is_unknown_after_a_few_millimetres() {
    FreeTravelPeak peak;
    for (float mm = 0; mm < 3.9f; mm += 0.05f) peak.update(mm, 0.4f);
    TEST_ASSERT_TRUE(std::isnan(peak.value()));
    peak.update(4.5f, NAN);
    TEST_ASSERT_TRUE(std::isnan(peak.value()));
    for (float mm = 4; mm < 7; mm += 0.05f) peak.update(mm, 0.4f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, peak.value());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_carriage_that_runs_free_leaves_the_level_alone);
    RUN_TEST(test_a_stop_leaves_the_level_alone);
    RUN_TEST(test_the_level_goes_down_with_a_carriage_that_gets_free);
    RUN_TEST(test_a_single_low_reading_leaves_the_level_alone);
    RUN_TEST(test_a_stop_shows_within_three_readings);
    RUN_TEST(test_a_spike_of_two_readings_is_no_stop);
    RUN_TEST(test_a_pass_begins_without_a_push);
    RUN_TEST(test_a_weak_push_that_goes_on_is_seen);
    RUN_TEST(test_a_push_takes_ten_millimetres_to_be_seen);
    RUN_TEST(test_a_stiff_spot_is_no_weak_push);
    RUN_TEST(test_free_travel_is_no_weak_push);
    RUN_TEST(test_a_push_just_over_the_limit_is_not_taken);
    RUN_TEST(test_a_push_with_gaps_is_one_push);
    RUN_TEST(test_only_the_first_weak_push_counts);
    RUN_TEST(test_a_second_pass_goes_the_other_way);
    RUN_TEST(test_a_board_without_that_sensor_has_no_weak_push);
    RUN_TEST(test_a_carriage_that_came_free_shows_it);
    RUN_TEST(test_a_fresh_reading_is_good);
    RUN_TEST(test_a_home_goes_on_for_300_ms_without_a_reading);
    RUN_TEST(test_one_reading_starts_the_wait_over);
    RUN_TEST(test_the_wait_survives_the_clock_running_over);
    RUN_TEST(test_an_alarm_ends_the_home_at_its_second_reading);
    RUN_TEST(test_a_single_alarm_word_does_not_end_the_home);
    RUN_TEST(test_a_lost_reply_between_two_alarms_does_not_hide_them);
    RUN_TEST(test_two_different_alarms_in_a_row_count_as_well);
    RUN_TEST(test_the_battery_warning_is_no_alarm);
    RUN_TEST(test_a_customers_machine_touches_twice);
    RUN_TEST(test_a_bench_touches_once);
    RUN_TEST(test_a_supply_that_sagged_for_a_moment_is_good_again);
    RUN_TEST(test_a_12_volt_supply_is_refused);
    RUN_TEST(test_a_supply_that_cannot_be_read_is_not_good);
    RUN_TEST(test_only_a_divider_on_a_supply_reads_a_supply);
    RUN_TEST(test_free_travel_leaves_the_contact_out);
    RUN_TEST(test_free_travel_is_unknown_after_a_few_millimetres);
    return UNITY_END();
}
