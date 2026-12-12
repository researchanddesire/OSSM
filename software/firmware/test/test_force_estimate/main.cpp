#include <unity.h>

#include <cmath>

#include "force_estimate_logic.h"

using namespace force_estimate;

void setUp() {}
void tearDown() {}

namespace {
const Constants c{};

// Duty that drives `amps` of winding current at `rpm` on `volts`.
float dutyFor(float amps, float volts, float rpm) {
    return (amps * c.ohms + c.keVoltsPerRpm * rpm) / volts * 100.0f;
}

Input held(float amps, float volts = 19.2f) {
    Input in;
    in.dutyPercent = dutyFor(amps, volts, 0);
    in.volts = volts;
    in.speedRpm = 0;
    return in;
}
}  // namespace

void test_winding_current_is_duty_voltage_less_back_emf_over_r() {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 19.2f * 0.5f / c.ohms, windingAmps(c, 50, 19.2f, 0));
    // At speed the back-EMF is taken off.
    const float rpm = 600;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (0.8f * 19.2f - c.keVoltsPerRpm * rpm) / c.ohms,
                             windingAmps(c, 80, 19.2f, rpm));
    // Signed: braking reads negative.
    TEST_ASSERT_TRUE(windingAmps(c, 10, 19.2f, 600) < 0);
}

void test_no_usable_input_gives_no_estimate() {
    Input in;
    TEST_ASSERT_FALSE(estimate(c, in).valid);
    in = held(1);
    in.volts = 5;  // not a supply
    TEST_ASSERT_FALSE(estimate(c, in).valid);
    in = held(1);
    in.speedRpm = NAN;
    TEST_ASSERT_FALSE(estimate(c, in).valid);
}

void test_a_held_push_reads_its_newtons_less_friction() {
    const Estimate e = estimate(c, held(2.0f));
    TEST_ASSERT_TRUE(e.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.newtonsPerAmp, e.currentNewtons);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.newtonsPerAmp - c.frictionNewtons, e.pushNewtons);
}

void test_a_free_carriage_reads_zero() {
    // Just enough current for friction, drag and the acceleration.
    Input in;
    in.volts = 19.2f;
    in.speedRpm = 600;  // 400 mm/s
    in.accelMmS2 = 2000;
    const float freeN = c.frictionNewtons + c.dragNewtonsPerMS * 0.4f + c.massKg * 2.0f;
    in.dutyPercent = dutyFor(freeN / c.newtonsPerAmp * 0.95f, 19.2f, 600);
    const Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(e.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 400, e.speedMmS);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, freeN, e.freeNewtons);
    TEST_ASSERT_EQUAL_FLOAT(0, e.pushNewtons);
    TEST_ASSERT_EQUAL_FLOAT(0, e.heldAmps);
}

void test_out_of_range_current_is_clipped() {
    Input in = held(1);
    in.dutyPercent = 100;
    in.volts = 48;
    const Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(e.clipped);
    TEST_ASSERT_EQUAL_FLOAT(c.maxWindingAmps, e.windingAmps);
}

void test_held_amps_agree_with_the_supply_reading_of_a_held_carriage() {
    // Held still at the reference voltage, the supply delivers duty x winding
    // current: the new scale must read what the old reading read.
    const float duty = 0.3f;
    const float winding = duty * 19.2f / c.ohms;
    const float supply = duty * winding;
    const float newtons = winding * c.newtonsPerAmp;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, supply, heldAmpsOfNewtons(c, newtons));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, newtons, newtonsOfHeldAmps(c, supply));
    TEST_ASSERT_EQUAL_FLOAT(0, heldAmpsOfNewtons(c, -5));
    TEST_ASSERT_EQUAL_FLOAT(0, heldAmpsOfNewtons(c, NAN));
}

void test_following_error_weight_falls_with_speed() {
    TEST_ASSERT_EQUAL_FLOAT(1, feWeight(c, 0));
    TEST_ASSERT_EQUAL_FLOAT(1, feWeight(c, c.feFullBelowMmS));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, feWeight(c, (c.feFullBelowMmS + c.feNoneAboveMmS) / 2));
    TEST_ASSERT_EQUAL_FLOAT(0, feWeight(c, c.feNoneAboveMmS));
    TEST_ASSERT_EQUAL_FLOAT(0, feWeight(c, 500));
    TEST_ASSERT_EQUAL_FLOAT(1, feWeight(c, -10));
    TEST_ASSERT_EQUAL_FLOAT(0, feWeight(c, NAN));
}

void test_following_error_shows_contact_before_the_current_rises() {
    Input in = held(0);  // no current yet
    in.haveFollowingError = true;
    in.followingErrorCounts = static_cast<int32_t>(2.0f * c.countsPerMm);  // 2 mm
    in.followingErrorAgeMs = 10;
    const Estimate e = estimate(c, in);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, e.feMm);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.feNewtonsPerMm, e.feNewtons);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.feNewtonsPerMm, e.pushNewtons);
    // Either sign of error is a push.
    in.followingErrorCounts = -in.followingErrorCounts;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.feNewtonsPerMm, estimate(c, in).pushNewtons);
}

void test_the_larger_signal_wins_so_a_hold_is_not_halved() {
    // The integral has worked the error away; the current still holds.
    Input in = held(2.0f);
    in.haveFollowingError = true;
    in.followingErrorCounts = 0;
    in.followingErrorAgeMs = 10;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f * c.newtonsPerAmp - c.frictionNewtons, estimate(c, in).pushNewtons);
}

void test_stale_or_fast_following_error_does_not_count() {
    Input in = held(0);
    in.haveFollowingError = true;
    in.followingErrorCounts = static_cast<int32_t>(3.0f * c.countsPerMm);
    in.followingErrorAgeMs = c.feMaxAgeMs + 1;
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).pushNewtons);
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).feWeight);
    // At speed: weight 0.
    in.followingErrorAgeMs = 10;
    in.speedRpm = 300;  // 200 mm/s
    in.dutyPercent = dutyFor(0, 19.2f, 300);
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).feWeight);
}

void test_the_free_lag_is_not_a_push_and_grows_with_a_soft_gain() {
    Input in;
    in.volts = 19.2f;
    in.speedRpm = 15;  // 10 mm/s: full weight
    in.dutyPercent = dutyFor(0, 19.2f, 15);
    in.haveFollowingError = true;
    in.followingErrorAgeMs = 10;
    const float freeLagMm = 10 * c.stockLagSeconds;
    in.followingErrorCounts = static_cast<int32_t>(std::lround(freeLagMm * c.countsPerMm));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, estimate(c, in).feNewtons);
    // At half the position gain the carriage trails twice as far for free.
    in.positionShare = 0.5f;
    in.followingErrorCounts = static_cast<int32_t>(std::lround(2 * freeLagMm * c.countsPerMm));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, estimate(c, in).feNewtons);
}

void test_softer_gains_mean_less_push_per_millimetre() {
    Input in = held(0);
    in.haveFollowingError = true;
    in.followingErrorCounts = static_cast<int32_t>(2.0f * c.countsPerMm);
    in.followingErrorAgeMs = 10;
    const float stock = estimate(c, in).feNewtons;
    in.positionShare = 0.5f;
    in.speedShare = 0.6f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, stock * 0.5f * 0.6f, estimate(c, in).feNewtons);
    // Nonsense shares count as the drive's own.
    in.positionShare = 0;
    in.speedShare = NAN;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, stock, estimate(c, in).feNewtons);
}

void test_acceleration_from_successive_speeds() {
    AccelFilter filter(1.0f, 100);  // no smoothing
    TEST_ASSERT_EQUAL_FLOAT(0, filter.update(0, 1000));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 5000, filter.update(100, 1020));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2500, filter.update(50, 1040));
    // The same reading time again changes nothing.
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2500, filter.update(900, 1040));
    // A gap starts again.
    TEST_ASSERT_EQUAL_FLOAT(0, filter.update(300, 2000));
    AccelFilter smooth(0.5f);
    smooth.update(0, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2500, smooth.update(100, 20));
}

void test_resistance_fits_from_a_held_carriage() {
    const float duty = 30, volts = 19.2f, ohms = 2.5f;
    const float winding = 0.3f * volts / ohms;
    const float supply = 0.3f * winding;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, ohms, fitOhms(duty, volts, supply, 0));
    TEST_ASSERT_TRUE(std::isnan(fitOhms(duty, volts, supply, 50)));    // moving
    TEST_ASSERT_TRUE(std::isnan(fitOhms(duty, volts, 0.05f, 0)));      // no push
}

void test_back_emf_fits_at_a_steady_speed() {
    const float ke = 0.03f, ohms = 2.0f, volts = 19.2f, rpm = 600, winding = 0.5f;
    const float duty = (winding * ohms + ke * rpm) / volts;
    const float supply = duty * winding;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, ke, fitKe(duty * 100, volts, supply, rpm, ohms));
    TEST_ASSERT_TRUE(std::isnan(fitKe(duty * 100, volts, supply, 20, ohms)));  // too slow
}

void test_source_names() {
    TEST_ASSERT_EQUAL_STRING("blend", sourceName(Source::Blend));
    TEST_ASSERT_EQUAL_STRING("supply", sourceName(Source::Supply));
}

void test_the_duty_at_rest_is_learned_and_only_at_rest() {
    DutyOffset offset(1.0f);  // no smoothing
    TEST_ASSERT_FALSE(offset.learned());
    TEST_ASSERT_EQUAL_FLOAT(0, offset.percent());
    // Bench, 2026-12-11: -4.13 % at rest, 0.004 A.
    offset.update(-4.13f, 0, 0.004f);
    TEST_ASSERT_TRUE(offset.learned());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -4.13f, offset.percent());
    offset.update(20, 300, 0.5f);      // moving
    offset.update(8, 0, 0.6f);         // pressing on something
    offset.update(-40, 0, 0.004f);     // not an offset
    offset.update(NAN, 0, 0.004f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -4.13f, offset.percent());
    DutyOffset smooth(0.5f);
    smooth.update(-4, 0, 0);
    smooth.update(-2, 0, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -3, smooth.percent());
    // Taken off, the bench's resting reading is no push.
    Input in;
    in.volts = 23.2f;
    in.speedRpm = 0;
    in.dutyPercent = -4.13f - offset.percent();
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).pushNewtons);
    in.dutyPercent = -4.13f;  // without it: about 16 N
    TEST_ASSERT_TRUE(estimate(c, in).pushNewtons > 10);
}

void test_lag_while_leaving_a_turn_round_is_not_a_push() {
    // Bench, 2026-12-11 rerun: 0.54-0.83 mm past the speed lag at
    // 1000-3400 mm/s^2 below the catch-up threshold, rod free.
    Input in;
    in.volts = 19.2f;
    in.speedRpm = 45;  // 30 mm/s
    in.dutyPercent = dutyFor(0, 19.2f, 45);
    in.haveFollowingError = true;
    in.followingErrorAgeMs = 10;
    in.accelMmS2 = 3400;
    const float lagMm = 30 * c.stockLagSeconds + 0.83f;
    in.followingErrorCounts = static_cast<int32_t>(std::lround(lagMm * c.countsPerMm));
    TEST_ASSERT_TRUE(estimate(c, in).feWeight * estimate(c, in).feNewtons < 10);
    // Slowing against the error (a body in the way): no allowance.
    in.accelMmS2 = -3400;
    TEST_ASSERT_TRUE(estimate(c, in).feNewtons > 15);
}

void test_an_error_read_at_speed_does_not_count_once_slow() {
    // Bench, 2026-12-11 rerun: 9 mm read at speed, counted at 45 mm/s: 182 N.
    Input in = held(0);
    in.haveFollowingError = true;
    in.followingErrorCounts = static_cast<int32_t>(9.0f * c.countsPerMm);
    in.followingErrorAgeMs = 40;
    in.followingErrorSpeedMmS = 150;
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).feNewtons);
    in.followingErrorSpeedMmS = 10;
    TEST_ASSERT_TRUE(estimate(c, in).feNewtons > 100);
    in.followingErrorAgeMs = 116;
    TEST_ASSERT_EQUAL_FLOAT(0, estimate(c, in).feNewtons);
}

void test_the_power_balance_is_the_winding_current_above_the_dead_band() {
    // Stall test, bench 2026-12-11: cap 40, duty 39.06 %, 0x0F 2.473 A.
    Input in;
    in.volts = 22.78f;
    in.speedRpm = 0;
    in.dutyPercent = 39.06f;
    in.supplyAmps = 2.473f;
    Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(e.fromBalance);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.33f, e.windingAmps);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 6.33f * c.newtonsPerAmp - c.frictionNewtons, e.pushNewtons);
    // Negative duty: negative winding current, same push.
    in.dutyPercent = -39.06f;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -6.33f, estimate(c, in).windingAmps);
    // Inside the dead band (cap 10: 9.76 %, 0.040 A): the model.
    in.dutyPercent = 9.76f;
    in.supplyAmps = 0.040f;
    e = estimate(c, in);
    TEST_ASSERT_FALSE(e.fromBalance);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, windingAmps(c, 9.76f, 22.78f, 0), e.windingAmps);
}

void test_a_moving_carriage_uses_the_power_balance_at_low_duty() {
    Input in;
    in.volts = 23.2f;
    in.speedRpm = 300;
    in.dutyPercent = 8.0f;
    in.supplyAmps = 0.1f;
    Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(e.fromBalance);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, (0.1f - c.supplyFloorAmps) / 0.08f, e.windingAmps);
    // Under the minimum duty it divides by the minimum.
    in.dutyPercent = 1.0f;
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, (0.1f - c.supplyFloorAmps) / (c.balanceMinDutyPercent / 100.0f),
                             estimate(c, in).windingAmps);
    // Slow with real supply current: the model.
    in.speedRpm = 30;
    TEST_ASSERT_FALSE(estimate(c, in).fromBalance);
}

void test_a_quiet_supply_means_no_push() {
    // Bench rerun on 4a60e5f: 30 rpm, duty +2.9 %, 0x0F at its 0.004 floor;
    // the model read about 1 A.
    Input in;
    in.volts = 23.2f;
    in.speedRpm = 30;
    in.dutyPercent = 2.9f + 4.2f;  // the rest offset taken off a positive duty
    in.supplyAmps = 0.004f;
    const Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(e.fromBalance);
    TEST_ASSERT_EQUAL_FLOAT(0, e.windingAmps);
    TEST_ASSERT_TRUE(e.pushNewtons < 3);
}

void test_a_turn_round_is_not_a_push() {
    // Bench, 2026-12-11: at a turn-round the carriage is slow but still
    // trails a command that has turned; its error read 200-380 N.
    Input in = held(0);
    in.haveFollowingError = true;
    in.followingErrorCounts = static_cast<int32_t>(15.0f * c.countsPerMm);
    in.followingErrorAgeMs = 10;
    TEST_ASSERT_TRUE(estimate(c, in).pushNewtons > 200);
    in.catchingUp = true;
    const Estimate e = estimate(c, in);
    TEST_ASSERT_EQUAL_FLOAT(0, e.feWeight);
    TEST_ASSERT_EQUAL_FLOAT(0, e.pushNewtons);

    CatchUp catchUp;
    TEST_ASSERT_FALSE(catchUp.update(c, 0, 1000, 0));
    // Gaining speed towards the target (error and acceleration agree).
    TEST_ASSERT_TRUE(catchUp.update(c, 9000, 1000, 100));
    TEST_ASSERT_TRUE(catchUp.update(c, -9000, -1000, 110));
    // Held for a while after, then not.
    TEST_ASSERT_TRUE(catchUp.update(c, 0, 1000, 110 + c.feCatchUpHoldMs));
    TEST_ASSERT_FALSE(catchUp.update(c, 0, 1000, 111 + c.feCatchUpHoldMs));
    // Slowing against the error (a body stopping the carriage) is not.
    CatchUp held;
    TEST_ASSERT_FALSE(held.update(c, -9000, 1000, 0));
    TEST_ASSERT_FALSE(held.update(c, 3000, 1000, 20));  // gentle
    TEST_ASSERT_FALSE(held.update(c, NAN, 1000, 40));
}

void test_power_balance_signal_and_the_model_below_the_dead_band() {
    // Held at 30 % on 19.2 V: winding = 0.3 x 19.2 / R, supply = 0.3 x winding.
    const float winding = 0.3f * 19.2f / c.ohms;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, winding, balanceAmps(30, 0.3f * winding, 5));
    TEST_ASSERT_TRUE(balanceAmps(-30, 0.3f * winding, 5) < 0);     // signed like the duty
    TEST_ASSERT_TRUE(std::isnan(balanceAmps(4, 0.01f, 5)));        // near zero duty
    TEST_ASSERT_TRUE(std::isnan(balanceAmps(30, NAN, 5)));
    Input in = held(1.0f);
    in.supplyAmps = 5.0f;  // disagrees on purpose; duty under balanceTrustDutyPercent
    const Estimate e = estimate(c, in);
    TEST_ASSERT_TRUE(std::isfinite(e.balanceNewtons));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f * c.newtonsPerAmp - c.frictionNewtons, e.pushNewtons);
    in.supplyAmps = NAN;
    TEST_ASSERT_TRUE(std::isnan(estimate(c, in).balanceAmps));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_winding_current_is_duty_voltage_less_back_emf_over_r);
    RUN_TEST(test_no_usable_input_gives_no_estimate);
    RUN_TEST(test_a_held_push_reads_its_newtons_less_friction);
    RUN_TEST(test_a_free_carriage_reads_zero);
    RUN_TEST(test_out_of_range_current_is_clipped);
    RUN_TEST(test_held_amps_agree_with_the_supply_reading_of_a_held_carriage);
    RUN_TEST(test_following_error_weight_falls_with_speed);
    RUN_TEST(test_following_error_shows_contact_before_the_current_rises);
    RUN_TEST(test_the_larger_signal_wins_so_a_hold_is_not_halved);
    RUN_TEST(test_stale_or_fast_following_error_does_not_count);
    RUN_TEST(test_the_free_lag_is_not_a_push_and_grows_with_a_soft_gain);
    RUN_TEST(test_softer_gains_mean_less_push_per_millimetre);
    RUN_TEST(test_acceleration_from_successive_speeds);
    RUN_TEST(test_resistance_fits_from_a_held_carriage);
    RUN_TEST(test_back_emf_fits_at_a_steady_speed);
    RUN_TEST(test_source_names);
    RUN_TEST(test_power_balance_signal_and_the_model_below_the_dead_band);
    RUN_TEST(test_a_turn_round_is_not_a_push);
    RUN_TEST(test_a_moving_carriage_uses_the_power_balance_at_low_duty);
    RUN_TEST(test_a_quiet_supply_means_no_push);
    RUN_TEST(test_the_power_balance_is_the_winding_current_above_the_dead_band);
    RUN_TEST(test_lag_while_leaving_a_turn_round_is_not_a_push);
    RUN_TEST(test_an_error_read_at_speed_does_not_count_once_slow);
    RUN_TEST(test_the_duty_at_rest_is_learned_and_only_at_rest);
    return UNITY_END();
}
