#include <unity.h>

#include <cmath>
#include <cstdint>

#include "drive_cap_logic.h"
#include "pressure_hold_logic.h"

void setUp() {}
void tearDown() {}

using namespace pressure_hold;

void test_knob_at_zero_asks_for_no_pressure() {
    TEST_ASSERT_TRUE(knobAtZero(0));
    TEST_ASSERT_TRUE(knobAtZero(1.9f));
    TEST_ASSERT_TRUE(knobAtZero(NAN));
    TEST_ASSERT_FALSE(knobAtZero(2.0f));
    TEST_ASSERT_TRUE(std::isnan(pressureCapPercent(0)));
    TEST_ASSERT_TRUE(std::isnan(pressureCapPercent(1)));
}

void test_pressure_maps_from_floor_to_top_and_rises() {
    const Config config;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, config.pressTopPercent, pressureCapPercent(100));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, config.pressFloorPercent, pressureCapPercent(2));
    float last = 0;
    for (int p = 2; p <= 100; ++p) {
        const float cap = pressureCapPercent(static_cast<float>(p));
        TEST_ASSERT_TRUE(cap >= last);
        TEST_ASSERT_TRUE(cap >= config.pressFloorPercent && cap <= config.pressTopPercent);
        last = cap;
    }
    // Over 100 is 100.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, config.pressTopPercent, pressureCapPercent(150));
}

void test_the_floor_presses_and_the_top_stays_well_under_the_drives_own() {
    const Config config;
    const drive_cap::Model model;
    // Just over what presses at all, and a firm but bounded top.
    TEST_ASSERT_TRUE(config.pressFloorPercent > model.stallOffsetPercent);
    TEST_ASSERT_TRUE(drive_cap::heldAmps(model, config.pressTopPercent) < 1.5f);
    // The approach cap clears the running floor at the approach speed.
    TEST_ASSERT_TRUE(config.approachCapPercent >= drive_cap::runningPercent(config.approachMmS));
}

void test_the_thermal_guard_scales_the_part_above_the_floor() {
    const Config config;
    const float full = pressureCapPercent(100, 100);
    const float half = pressureCapPercent(100, 50);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, config.pressFloorPercent + (full - config.pressFloorPercent) / 2, half);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, config.pressFloorPercent, pressureCapPercent(100, 0));
    // Never above the unguarded value.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, full, pressureCapPercent(100, 140));
}

void test_past_contact_maps_onto_millimetres() {
    const Config config;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0, pastContactMm(0));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.maxPastContactMm, pastContactMm(100));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, pastContactMm(25));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.maxPastContactMm, pastContactMm(500));
}

void test_motion_is_steady_around_fifty_pulse_below_wave_above() {
    const Config config;
    TEST_ASSERT_EQUAL(static_cast<int>(Motion::Steady), static_cast<int>(motionFor(50).motion));
    TEST_ASSERT_EQUAL(static_cast<int>(Motion::Steady), static_cast<int>(motionFor(45).motion));
    TEST_ASSERT_EQUAL(static_cast<int>(Motion::Steady), static_cast<int>(motionFor(55).motion));
    const auto slowPulse = motionFor(44);
    const auto fastPulse = motionFor(0);
    TEST_ASSERT_EQUAL(static_cast<int>(Motion::Pulse), static_cast<int>(slowPulse.motion));
    TEST_ASSERT_TRUE(fastPulse.hz > slowPulse.hz);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.pulseMaxHz, fastPulse.hz);
    const auto slowWave = motionFor(56);
    const auto fastWave = motionFor(100);
    TEST_ASSERT_EQUAL(static_cast<int>(Motion::Wave), static_cast<int>(slowWave.motion));
    TEST_ASSERT_TRUE(fastWave.hz > slowWave.hz);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.waveMaxHz, fastWave.hz);
    TEST_ASSERT_TRUE(slowWave.hz >= config.waveMinHz);
}

void test_steady_shape_is_always_the_top() {
    for (uint32_t t = 0; t < 10000; t += 137) TEST_ASSERT_EQUAL_FLOAT(1.0f, shapeAt(Motion::Steady, 1.0f, t));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, shapeAt(Motion::Pulse, 0, 500));
}

void test_wave_starts_at_the_top_and_reaches_the_bottom_half_a_period_later() {
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, shapeAt(Motion::Wave, 0.5f, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, shapeAt(Motion::Wave, 0.5f, 1000));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.5f, shapeAt(Motion::Wave, 0.5f, 500));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, shapeAt(Motion::Wave, 0.5f, 2000));
}

void test_pulse_is_a_square_with_soft_edges_and_no_jumps() {
    // 1 Hz: top around 0.25 s, bottom around 0.75 s.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, shapeAt(Motion::Pulse, 1.0f, 250));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, shapeAt(Motion::Pulse, 1.0f, 750));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, shapeAt(Motion::Pulse, 1.0f, 500));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.5f, shapeAt(Motion::Pulse, 1.0f, 0));
    float last = shapeAt(Motion::Pulse, 1.0f, 0);
    for (uint32_t t = 1; t <= 3000; ++t) {
        const float now = shapeAt(Motion::Pulse, 1.0f, t);
        TEST_ASSERT_TRUE(now >= -0.0001f && now <= 1.0001f);
        // 200 ms edges: at most about 1.6 % a millisecond.
        TEST_ASSERT_TRUE(std::fabs(now - last) < 0.02f);
        last = now;
    }
}

void test_swing_dips_the_cap_toward_the_floor() {
    const Config config;
    const float cap = 20.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cap, modulatedCapPercent(cap, 100, 1.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.pressFloorPercent, modulatedCapPercent(cap, 100, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cap - (cap - config.pressFloorPercent) / 2, modulatedCapPercent(cap, 50, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, cap, modulatedCapPercent(cap, 0, 0.0f));
    TEST_ASSERT_TRUE(std::isnan(modulatedCapPercent(NAN, 50, 0.5f)));
    // Never under the floor, never over the pressure.
    for (int s = 0; s <= 100; s += 10)
        for (float shape = 0; shape <= 1.0f; shape += 0.1f) {
            const float m = modulatedCapPercent(cap, static_cast<float>(s), shape);
            TEST_ASSERT_TRUE(m >= config.pressFloorPercent - 0.001f && m <= cap + 0.001f);
        }
}

void test_the_cap_pacer_limits_writes_but_lowers_at_once() {
    Config config;
    CapPacer pacer;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f, pacer.next(20.2f, 0, config));
    // A rise waits for the update interval.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 20.0f, pacer.next(22.0f, 50, config));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 22.0f, pacer.next(22.0f, 100, config));
    // A drop of a whole percent goes at once.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 15.0f, pacer.next(15.0f, 110, config));
    // Less than a percent waits.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 15.0f, pacer.next(14.6f, 120, config));
    TEST_ASSERT_TRUE(std::isnan(pacer.next(NAN, 130, config)));
}

void test_contact_needs_several_new_readings_in_a_row() {
    Config config;
    ContactDetector detector;
    detector.start(1000);
    ContactReading reading;
    reading.speedMmS = config.approachMmS;
    reading.lagMm = 0.3f;
    uint32_t seq = 1;
    // Free travel: nothing.
    for (int i = 0; i < 20; ++i) {
        reading.sequence = seq++;
        reading.nowMs = 1400 + i * 20;
        TEST_ASSERT_FALSE(detector.sample(reading, config));
    }
    // Lag over the allowance with the carriage still moving (a weak cap
    // falling behind, as on the bench): nothing.
    reading.lagMm = 6.0f;
    reading.measuredSpeedMmS = 13.0f;
    for (int i = 0; i < 10; ++i) {
        reading.sequence = seq++;
        TEST_ASSERT_FALSE(detector.sample(reading, config));
    }
    // No speed reading: lag alone is not enough either.
    reading.measuredSpeedMmS = NAN;
    for (int i = 0; i < 5; ++i) {
        reading.sequence = seq++;
        TEST_ASSERT_FALSE(detector.sample(reading, config));
    }
    // Lag over the allowance and the carriage stopped: three new readings
    // in a row.
    reading.lagMm = 3.0f;
    reading.measuredSpeedMmS = 1.0f;
    reading.sequence = seq++;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    // The same reading again does not count.
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.sequence = seq++;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.sequence = seq++;
    TEST_ASSERT_TRUE(detector.sample(reading, config));
    TEST_ASSERT_EQUAL(static_cast<int>(ContactCause::Lag), static_cast<int>(detector.cause()));
}

void test_a_hold_on_nothing_is_seen() {
    Config config;
    TEST_ASSERT_TRUE(holdLooksFree(0.03f, 0, config));  // the bench hold
    TEST_ASSERT_FALSE(holdLooksFree(1.0f, 0, config));
    TEST_ASSERT_FALSE(holdLooksFree(0.03f, 20, config));
    TEST_ASSERT_FALSE(holdLooksFree(NAN, 0, config));
}

void test_the_knob_jitter_is_held_off() {
    Config config;
    SteadyKnob knob;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 9, knob.update(9, config));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 9, knob.update(8, config));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 9, knob.update(10, config));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 12, knob.update(12, config));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1, knob.update(1, config));  // to zero at once
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 100, knob.update(100, config));
}

void test_a_break_in_the_readings_starts_the_count_again() {
    Config config;
    ContactDetector detector;
    detector.start(0);
    ContactReading reading;
    reading.nowMs = 1000;
    reading.forcePercent = 60;
    reading.sequence = 1;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.sequence = 2;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.forcePercent = 5;
    reading.sequence = 3;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.forcePercent = 60;
    reading.sequence = 4;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.sequence = 5;
    TEST_ASSERT_FALSE(detector.sample(reading, config));
    reading.sequence = 6;
    TEST_ASSERT_TRUE(detector.sample(reading, config));
    TEST_ASSERT_EQUAL(static_cast<int>(ContactCause::Force), static_cast<int>(detector.cause()));
}

void test_the_ramp_up_is_ignored() {
    Config config;
    ContactDetector detector;
    detector.start(1000);
    ContactReading reading;
    reading.held = true;
    for (uint32_t i = 0; i < 10; ++i) {
        reading.sequence = i + 1;
        reading.nowMs = 1000 + i * 20;  // all within ignoreFirstMs
        TEST_ASSERT_FALSE(detector.sample(reading, config));
    }
}

void test_a_soft_drive_gets_a_wider_lag_allowance() {
    Config config;
    const float stock = ContactDetector::allowanceMm(config.approachMmS, 1.0f, config);
    const float soft = ContactDetector::allowanceMm(config.approachMmS, 2.86f, config);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, stock * 2.86f, soft);
    ContactDetector detector;
    detector.start(0);
    ContactReading reading;
    reading.nowMs = 1000;
    reading.speedMmS = config.approachMmS;
    reading.lagScale = 2.86f;
    reading.lagMm = stock + 0.5f;  // held for a stock drive, free for this one
    for (uint32_t i = 1; i <= 5; ++i) {
        reading.sequence = i;
        TEST_ASSERT_FALSE(detector.sample(reading, config));
    }
}

void test_targets_stay_inside_the_keepout() {
    const Config config;
    const float stroke = 120.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 55.0f, holdTargetMm(50, 5, stroke));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, stroke - config.keepoutMm, holdTargetMm(110, 20, stroke));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f + config.maxPastContactMm, holdTargetMm(50, 99, stroke));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50.0f - config.backOffMm, retractTargetMm(50, stroke));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.keepoutMm, retractTargetMm(3, stroke));
    // A stroke too short for the keepout keeps the carriage at the inner end.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.keepoutMm, clampDepth(5, 10));
}

void test_relief_backs_off_briefly_before_the_drive_halves() {
    const Config config;
    const float stroke = 120, contact = 50, hold = 55;
    // Not in the first period.
    for (uint32_t t = 0; t < config.reliefEveryMs; t += 50) {
        const auto target = keeperTarget(StallKeeper::Relief, t, contact, hold, stroke);
        TEST_ASSERT_FALSE(target.relief);
        TEST_ASSERT_FLOAT_WITHIN(0.001f, hold, target.depthMm);
    }
    // Backed off behind the contact point, for reliefForMs.
    const auto backed = keeperTarget(StallKeeper::Relief, config.reliefEveryMs + 10, contact, hold, stroke);
    TEST_ASSERT_TRUE(backed.relief);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, contact - config.reliefMm, backed.depthMm);
    TEST_ASSERT_FALSE(
        keeperTarget(StallKeeper::Relief, config.reliefEveryMs + config.reliefForMs + 10, contact, hold, stroke).relief);
    // Never pressing longer than the drive's stall time without a relief.
    TEST_ASSERT_TRUE(config.reliefEveryMs < config.stallMs);
}

void test_dither_swings_around_the_hold_target() {
    const Config config;
    float low = 1e9f, high = -1e9f;
    for (uint32_t t = 0; t < 2000; t += 5) {
        const auto target = keeperTarget(StallKeeper::Dither, t, 50, 55, 120);
        TEST_ASSERT_FALSE(target.relief);
        if (target.depthMm < low) low = target.depthMm;
        if (target.depthMm > high) high = target.depthMm;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 55 - config.ditherMm, low);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 55 + config.ditherMm, high);
    // Rewrite and None leave the target alone.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 55, keeperTarget(StallKeeper::Rewrite, 2500, 50, 55, 120).depthMm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 55, keeperTarget(StallKeeper::None, 2500, 50, 55, 120).depthMm);
}

void test_rewrite_comes_before_the_stall_time() {
    const Config config;
    TEST_ASSERT_FALSE(rewriteDue(StallKeeper::Rewrite, config.rewriteEveryMs - 1));
    TEST_ASSERT_TRUE(rewriteDue(StallKeeper::Rewrite, config.rewriteEveryMs));
    TEST_ASSERT_FALSE(rewriteDue(StallKeeper::Relief, 10000));
    TEST_ASSERT_TRUE(config.rewriteEveryMs < config.stallMs);
}

void test_lost_telemetry() {
    const Config config;
    TEST_ASSERT_TRUE(telemetryLost(false, 1000, 1000));
    TEST_ASSERT_TRUE(telemetryLost(true, 0, 1000));
    TEST_ASSERT_FALSE(telemetryLost(true, 1000, 1000 + config.staleMs));
    TEST_ASSERT_TRUE(telemetryLost(true, 1000, 1001 + config.staleMs));
    // Stamped just after the caller read the clock: fresh, not wrapped.
    TEST_ASSERT_FALSE(telemetryLost(true, 1005, 1000));
}

void test_halving_is_read_from_the_held_force() {
    TEST_ASSERT_TRUE(looksHalved(60, 30));
    TEST_ASSERT_FALSE(looksHalved(60, 50));
    TEST_ASSERT_FALSE(looksHalved(5, 1));  // too little to tell
    TEST_ASSERT_FALSE(looksHalved(NAN, 1));
}

void test_names() {
    TEST_ASSERT_EQUAL_STRING("holding", phaseName(Phase::Holding));
    TEST_ASSERT_EQUAL_STRING("knobZero", retractName(Retract::KnobZero));
    TEST_ASSERT_EQUAL_STRING("wave", motionName(Motion::Wave));
    TEST_ASSERT_EQUAL_STRING("rewrite", stallKeeperName(StallKeeper::Rewrite));
    TEST_ASSERT_EQUAL_STRING("lag", contactCauseName(ContactCause::Lag));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_knob_at_zero_asks_for_no_pressure);
    RUN_TEST(test_pressure_maps_from_floor_to_top_and_rises);
    RUN_TEST(test_the_floor_presses_and_the_top_stays_well_under_the_drives_own);
    RUN_TEST(test_the_thermal_guard_scales_the_part_above_the_floor);
    RUN_TEST(test_past_contact_maps_onto_millimetres);
    RUN_TEST(test_motion_is_steady_around_fifty_pulse_below_wave_above);
    RUN_TEST(test_steady_shape_is_always_the_top);
    RUN_TEST(test_wave_starts_at_the_top_and_reaches_the_bottom_half_a_period_later);
    RUN_TEST(test_pulse_is_a_square_with_soft_edges_and_no_jumps);
    RUN_TEST(test_swing_dips_the_cap_toward_the_floor);
    RUN_TEST(test_the_cap_pacer_limits_writes_but_lowers_at_once);
    RUN_TEST(test_contact_needs_several_new_readings_in_a_row);
    RUN_TEST(test_a_break_in_the_readings_starts_the_count_again);
    RUN_TEST(test_the_ramp_up_is_ignored);
    RUN_TEST(test_a_soft_drive_gets_a_wider_lag_allowance);
    RUN_TEST(test_targets_stay_inside_the_keepout);
    RUN_TEST(test_relief_backs_off_briefly_before_the_drive_halves);
    RUN_TEST(test_dither_swings_around_the_hold_target);
    RUN_TEST(test_rewrite_comes_before_the_stall_time);
    RUN_TEST(test_lost_telemetry);
    RUN_TEST(test_halving_is_read_from_the_held_force);
    RUN_TEST(test_a_hold_on_nothing_is_seen);
    RUN_TEST(test_the_knob_jitter_is_held_off);
    RUN_TEST(test_names);
    return UNITY_END();
}
