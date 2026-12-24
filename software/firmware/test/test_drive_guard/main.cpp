#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstring>

#include "drive_guard_logic.h"

void setUp() {}
void tearDown() {}

using namespace drive_guard;

namespace {
// Feeds one reading every 50 ms (the guard's tick) for `ms`.
void hold(ThermalGuard &guard, float tempC, uint32_t &now, uint32_t ms) {
    for (uint32_t end = now + ms; now < end; now += 50) guard.update(tempC, now);
}
void hold(SupplyGuard &guard, float volts, uint32_t &now, uint32_t ms) {
    for (uint32_t end = now + ms; now < end; now += 50) guard.update(volts, now);
}
}  // namespace

// ---------------------------------------------------------------- alarms

void test_each_manual_alarm_has_a_message_and_a_recovery() {
    const uint16_t codes[] = {0x10, 0x12, 0x14, 0x15, 0x33};
    for (uint16_t code : codes) {
        const AlarmInfo a = describeAlarm(code);
        TEST_ASSERT_EQUAL_UINT16(code, a.code);
        TEST_ASSERT_TRUE(std::strlen(a.message) > 0);
        TEST_ASSERT_TRUE(std::strlen(a.recovery) > 0);
        TEST_ASSERT_TRUE(std::strlen(a.title) <= 21);
    }
    TEST_ASSERT_EQUAL(AlarmKind::None, describeAlarm(0).kind);
}

void test_battery_is_information_and_the_rest_halt() {
    TEST_ASSERT_EQUAL(AlarmKind::Info, describeAlarm(0x10).kind);
    TEST_ASSERT_FALSE(describeAlarm(0x10).rehome);
    TEST_ASSERT_EQUAL(AlarmKind::Halt, describeAlarm(0x12).kind);
    TEST_ASSERT_EQUAL(AlarmKind::Halt, describeAlarm(0x14).kind);
    TEST_ASSERT_EQUAL(AlarmKind::Halt, describeAlarm(0x15).kind);
    TEST_ASSERT_EQUAL(AlarmKind::Halt, describeAlarm(0x77).kind);
    TEST_ASSERT_EQUAL_STRING("overflow", describeAlarm(0x12).id);
    TEST_ASSERT_EQUAL_STRING("stall", describeAlarm(0x14).id);
    TEST_ASSERT_EQUAL_STRING("overvoltage", describeAlarm(0x15).id);
    TEST_ASSERT_TRUE(describeAlarm(0x12).rehome);
}

void test_the_recovery_steps_say_what_the_brief_asks() {
    // Overflow: re-home. Over-voltage: a bigger supply or a brake resistor.
    // Stall: a fault to report (units digit 0 means it should never appear).
    TEST_ASSERT_NOT_NULL(std::strstr(describeAlarm(0x12).recovery, "re-home"));
    TEST_ASSERT_NOT_NULL(std::strstr(describeAlarm(0x15).recovery, "bigger power supply"));
    TEST_ASSERT_NOT_NULL(std::strstr(describeAlarm(0x15).recovery, "brake resistor"));
    TEST_ASSERT_NOT_NULL(std::strstr(describeAlarm(0x14).recovery, "report"));
}

void test_a_halting_alarm_is_news_once_until_it_clears() {
    AlarmWatch watch;
    TEST_ASSERT_FALSE(watch.update(0));
    TEST_ASSERT_FALSE(watch.update(0x10));  // information only
    TEST_ASSERT_TRUE(watch.update(0x12));
    TEST_ASSERT_FALSE(watch.update(0x12));
    TEST_ASSERT_FALSE(watch.update(0x12));
    TEST_ASSERT_TRUE(watch.update(0x15));   // a different alarm is news
    TEST_ASSERT_FALSE(watch.update(0));
    TEST_ASSERT_TRUE(watch.update(0x15));   // back after clearing
    TEST_ASSERT_EQUAL_UINT32(3, watch.count());
}

// --------------------------------------------------------------- thermal

void test_cool_motor_is_left_alone() {
    ThermalGuard guard;
    uint32_t now = 0;
    TEST_ASSERT_EQUAL(Thermal::Unknown, guard.level());
    TEST_ASSERT_EQUAL(100, guard.capPercent());
    hold(guard, 40, now, 5000);
    TEST_ASSERT_EQUAL(Thermal::Normal, guard.level());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, guard.speedShare());
    TEST_ASSERT_EQUAL(100, guard.capPercent());
}

void test_bad_reads_are_ignored() {
    ThermalGuard guard;
    uint32_t now = 0;
    hold(guard, 40, now, 3000);
    guard.update(NAN, now);
    guard.update(500, now + 50);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 40.0f, guard.temperatureC());
    TEST_ASSERT_EQUAL(Thermal::Normal, guard.level());
}

void test_one_degree_spike_does_not_change_the_level() {
    ThermalGuard guard;
    uint32_t now = 0;
    hold(guard, 59, now, 10000);
    guard.update(70, now);  // one bad reading
    now += 50;
    hold(guard, 59, now, 200);
    TEST_ASSERT_EQUAL(Thermal::Normal, guard.level());
}

void test_derating_grows_with_temperature() {
    ThermalGuard guard;
    uint32_t now = 0;
    hold(guard, 62, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Warm, guard.level());
    TEST_ASSERT_EQUAL(100, guard.capPercent());
    hold(guard, 70, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Derating, guard.level());
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.75f, guard.speedShare());
    TEST_ASSERT_INT_WITHIN(1, 75, guard.capPercent());
    hold(guard, 75, now, 10000);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, guard.speedShare());
    TEST_ASSERT_INT_WITHIN(1, 50, guard.capPercent());
}

void test_hot_latches_until_cooled_to_resume() {
    ThermalGuard guard;
    uint32_t now = 0;
    hold(guard, 82, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Hot, guard.level());
    TEST_ASSERT_TRUE(guard.hot());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, guard.speedShare());
    hold(guard, 70, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Hot, guard.level());  // still cooling
    hold(guard, 58, now, 10000);
    TEST_ASSERT_FALSE(guard.hot());
    TEST_ASSERT_EQUAL(Thermal::Warm, guard.level());  // inside warn's hysteresis
    hold(guard, 55, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Normal, guard.level());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 82.0f, guard.peakC());
}

void test_derating_has_hysteresis() {
    ThermalGuard guard;
    uint32_t now = 0;
    hold(guard, 66, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Derating, guard.level());
    hold(guard, 64, now, 10000);  // inside the 2 C band
    TEST_ASSERT_EQUAL(Thermal::Derating, guard.level());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, guard.speedShare());  // but nothing is taken
    hold(guard, 62, now, 10000);
    TEST_ASSERT_EQUAL(Thermal::Warm, guard.level());
}

// ---------------------------------------------------------------- supply

void test_top_speed_follows_the_settled_supply() {
    SupplyGuard guard;
    uint32_t now = 0;
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, guard.topSpeedMmS(1000.0f));  // nothing read yet
    hold(guard, 19.2f, now, 2000);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 19.2f * 46.0f, guard.topSpeedMmS(1000.0f));
    TEST_ASSERT_TRUE(guard.topSpeedMmS(1000.0f) > 838.0f);  // never below what the rig reached
    hold(guard, 24.0f, now, 20000);
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, guard.topSpeedMmS(1000.0f));
}

void test_turn_round_pumps_do_not_raise_the_top_speed() {
    SupplyGuard guard;
    uint32_t now = 0;
    hold(guard, 19.2f, now, 2000);
    // A 25 V pump of 60 ms at every turn-round, four a second.
    for (int i = 0; i < 40; ++i) {
        hold(guard, 25.0f, now, 50);
        hold(guard, 19.2f, now, 200);
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 19.2f, guard.settledVolts());
    TEST_ASSERT_TRUE(guard.topSpeedMmS(1000.0f) < 19.6f * 46.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 25.0f, guard.maxPeakVolts());
}

void test_a_bad_reading_never_caps_and_a_low_supply_warns() {
    SupplyGuard guard;
    uint32_t now = 0;
    hold(guard, 6.0f, now, 2000);  // below what SupplyAverage accepts
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, guard.topSpeedMmS(1000.0f));
    TEST_ASSERT_FALSE(guard.low());
    hold(guard, 13.0f, now, 2000);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 13.0f * 46.0f, guard.topSpeedMmS(1000.0f));
    TEST_ASSERT_TRUE(guard.low());
    SupplyConfig floorOnly;
    floorOnly.reachMmSPerVolt = 1.0f;
    guard.setConfig(floorOnly);
    TEST_ASSERT_EQUAL_FLOAT(300.0f, guard.topSpeedMmS(1000.0f));
}

void test_pumps_far_from_the_alarm_change_nothing() {
    SupplyGuard guard;
    uint32_t now = 0;
    for (int i = 0; i < 20; ++i) {
        hold(guard, 26.0f, now, 50);
        hold(guard, 19.2f, now, 200);
    }
    TEST_ASSERT_EQUAL_FLOAT(1.0f, guard.accelShare());
    TEST_ASSERT_FALSE(guard.softening());
}

void test_pumps_of_a_24_volt_supply_change_nothing() {
    SupplyGuard guard;
    uint32_t now = 0;
    // The Test Rig's supply rose from 23.3 to 29.3 V at Speed 80. At Speed
    // 100 that makes 32.7 V (calculated).
    for (int i = 0; i < 100; ++i) {
        hold(guard, 32.7f, now, 50);
        hold(guard, 23.3f, now, 100);
    }
    TEST_ASSERT_EQUAL_FLOAT(1.0f, guard.accelShare());
    TEST_ASSERT_FALSE(guard.softening());
}

void test_braking_is_softest_where_the_motors_supply_range_ends() {
    // Nobody knows the alarm's level, but it has to be above that range.
    const SupplyGuard guard;
    TEST_ASSERT_EQUAL_FLOAT(guard.config().minAccelShare, guard.shareForPeak(motor_supply::maximumVolts));
}

void test_pumps_near_the_alarm_soften_braking_and_it_comes_back_slowly() {
    SupplyGuard guard;
    uint32_t now = 0;
    hold(guard, 28.0f, now, 1000);
    hold(guard, 34.5f, now, 50);  // halfway from 33 to 36 V
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.7f, guard.accelShare());
    TEST_ASSERT_TRUE(guard.softening());
    hold(guard, 37.0f, now, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.4f, guard.accelShare());
    // Back to 28 V: the peak decays at 1 V/s, then the share returns at
    // 0.1 a second.
    hold(guard, 28.0f, now, 2000);
    TEST_ASSERT_TRUE(guard.accelShare() < 0.7f);
    hold(guard, 28.0f, now, 10000);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, guard.accelShare());
}

void test_share_for_peak_is_monotonic() {
    SupplyGuard guard;
    float last = 1.0f;
    for (float v = 20.0f; v < 40.0f; v += 0.25f) {
        const float s = guard.shareForPeak(v);
        TEST_ASSERT_TRUE(s <= last);
        TEST_ASSERT_TRUE(s >= 0.4f - 1e-6f);
        last = s;
    }
}

void test_reach_fit_counts_only_saturated_fast_samples() {
    ReachFit fit;
    TEST_ASSERT_TRUE(std::isnan(fit.mmSPerVolt()));
    fit.sample(80.0f, 19.2f, 900.0f);   // not saturated
    fit.sample(99.0f, 19.2f, 100.0f);   // too slow
    TEST_ASSERT_EQUAL_UINT32(0, fit.samples());
    fit.sample(-98.0f, 19.2f, -820.0f); // either direction
    fit.sample(99.0f, 19.0f, 838.0f);
    TEST_ASSERT_EQUAL_UINT32(2, fit.samples());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 838.0f / 19.0f, fit.mmSPerVolt());
    TEST_ASSERT_EQUAL_FLOAT(838.0f, fit.speedMmS());
}

// ------------------------------------------------------ the speed ceiling

void test_ceiling_falls_at_once_and_rises_slowly() {
    SpeedCeiling ceiling;
    TEST_ASSERT_EQUAL_FLOAT(1000.0f, ceiling.update(1000.0f, 0));
    TEST_ASSERT_EQUAL_FLOAT(500.0f, ceiling.update(500.0f, 50));
    // Lifted to 1000: 100 mm/s per second.
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 600.0f, ceiling.update(1000.0f, 1050));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 1000.0f, ceiling.update(1000.0f, 6050));
}

void test_clamps_leave_moves_under_the_ceiling_alone() {
    TEST_ASSERT_EQUAL_UINT32(4000, clampSpeedHz(4000, 0));
    TEST_ASSERT_EQUAL_UINT32(4000, clampSpeedHz(4000, 5000));
    TEST_ASSERT_EQUAL_UINT32(3000, clampSpeedHz(4000, 3000));
    TEST_ASSERT_EQUAL_INT32(10000, scaleAcceleration(10000, 1.0f));
    TEST_ASSERT_EQUAL_INT32(4000, scaleAcceleration(10000, 0.4f));
    TEST_ASSERT_EQUAL_INT32(1, scaleAcceleration(2, 0.1f));
    TEST_ASSERT_EQUAL_INT32(0, scaleAcceleration(0, 0.5f));
    TEST_ASSERT_EQUAL_INT32(500, scaleAcceleration(10000, 0.0f));  // never below 5 %
}

void test_a_running_move_keeps_the_brake_it_was_planned_with() {
    // From rest: the softer one.
    TEST_ASSERT_EQUAL_INT32(4000, accelerationForMove(10000, 0.4f, false, 10000));
    // On the way: what the driver has, never less.
    TEST_ASSERT_EQUAL_INT32(10000, accelerationForMove(10000, 0.4f, true, 10000));
    TEST_ASSERT_EQUAL_INT32(7000, accelerationForMove(10000, 0.4f, true, 7000));
    TEST_ASSERT_EQUAL_INT32(4000, accelerationForMove(10000, 0.4f, true, 3000));
    // A target that asks for less gets what it asks for, and never more.
    TEST_ASSERT_EQUAL_INT32(5000, accelerationForMove(5000, 0.4f, true, 10000));
    // One that asks for more than the move had: at least the move's own.
    TEST_ASSERT_EQUAL_INT32(10000, accelerationForMove(20000, 0.4f, true, 10000));
    TEST_ASSERT_EQUAL_INT32(8000, accelerationForMove(20000, 0.4f, true, 5000));
    // Nothing to soften: as if there were no protection.
    TEST_ASSERT_EQUAL_INT32(5000, accelerationForMove(5000, 1.0f, true, 10000));
    TEST_ASSERT_EQUAL_INT32(20000, accelerationForMove(20000, 1.0f, true, 10000));
}

// ------------------------------------------------------------- summary

void test_notice_is_the_most_serious() {
    NoticeInput in;
    TEST_ASSERT_EQUAL(Notice::Ok, notice(in));
    in.topSpeedCapped = true;
    TEST_ASSERT_EQUAL(Notice::TopSpeed, notice(in));
    in.thermal = Thermal::Warm;
    TEST_ASSERT_EQUAL(Notice::Warm, notice(in));
    in.lowSupply = true;
    TEST_ASSERT_EQUAL(Notice::LowSupply, notice(in));
    in.softening = true;
    TEST_ASSERT_EQUAL(Notice::Softening, notice(in));
    in.thermal = Thermal::Derating;
    TEST_ASSERT_EQUAL(Notice::Derating, notice(in));
    in.thermal = Thermal::Hot;
    TEST_ASSERT_EQUAL(Notice::Hot, notice(in));
    in.alarm = 0x10;  // information only
    TEST_ASSERT_EQUAL(Notice::Hot, notice(in));
    in.alarm = 0x15;
    TEST_ASSERT_EQUAL(Notice::Alarm, notice(in));
}

void test_header_text_fits_the_header() {
    char text[24];
    const Notice all[] = {Notice::Alarm, Notice::Hot, Notice::Derating, Notice::Softening,
                          Notice::LowSupply, Notice::Warm};
    for (Notice n : all) {
        headerText(n, 100.0f, 36.0f, text, sizeof(text));
        TEST_ASSERT_TRUE(std::strlen(text) > 0);
        TEST_ASSERT_TRUE(std::strlen(text) <= 21);
    }
    headerText(Notice::Ok, 40.0f, 19.0f, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("", text);
    headerText(Notice::Derating, 68.4f, 19.0f, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("Hot 68C: slowed", text);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_each_manual_alarm_has_a_message_and_a_recovery);
    RUN_TEST(test_battery_is_information_and_the_rest_halt);
    RUN_TEST(test_the_recovery_steps_say_what_the_brief_asks);
    RUN_TEST(test_a_halting_alarm_is_news_once_until_it_clears);
    RUN_TEST(test_cool_motor_is_left_alone);
    RUN_TEST(test_bad_reads_are_ignored);
    RUN_TEST(test_one_degree_spike_does_not_change_the_level);
    RUN_TEST(test_derating_grows_with_temperature);
    RUN_TEST(test_hot_latches_until_cooled_to_resume);
    RUN_TEST(test_derating_has_hysteresis);
    RUN_TEST(test_top_speed_follows_the_settled_supply);
    RUN_TEST(test_turn_round_pumps_do_not_raise_the_top_speed);
    RUN_TEST(test_a_bad_reading_never_caps_and_a_low_supply_warns);
    RUN_TEST(test_pumps_far_from_the_alarm_change_nothing);
    RUN_TEST(test_pumps_of_a_24_volt_supply_change_nothing);
    RUN_TEST(test_braking_is_softest_where_the_motors_supply_range_ends);
    RUN_TEST(test_pumps_near_the_alarm_soften_braking_and_it_comes_back_slowly);
    RUN_TEST(test_share_for_peak_is_monotonic);
    RUN_TEST(test_reach_fit_counts_only_saturated_fast_samples);
    RUN_TEST(test_ceiling_falls_at_once_and_rises_slowly);
    RUN_TEST(test_clamps_leave_moves_under_the_ceiling_alone);
    RUN_TEST(test_a_running_move_keeps_the_brake_it_was_planned_with);
    RUN_TEST(test_notice_is_the_most_serious);
    RUN_TEST(test_header_text_fits_the_header);
    return UNITY_END();
}
