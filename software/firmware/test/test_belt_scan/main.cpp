#include <unity.h>

#include <cmath>
#include <initializer_list>

#include "belt_scan_logic.h"

using belt_scan::Detector;
using belt_scan::Outcome;

void setUp() {}
void tearDown() {}

// Bench scan 2 (2026-12-13, belt held the servo's full output): commanded mm
// past homing's stop and board current over idle at each 0.1 mm step.
static const float bench[][2] = {
    {-3.00f, 0.49f},
    {-2.90f, 1.65f},
    {-2.80f, 3.32f},
    {-2.70f, 5.37f},
    {-2.60f, 9.32f},
    {-2.50f, 11.65f},
    {-2.40f, 16.33f},
    {-2.30f, 18.45f},
    {-2.20f, 21.85f},
    {-2.10f, 26.05f},
    {-2.00f, 28.93f},
    {-1.90f, 33.72f},
    {-1.80f, 35.09f},
    {-1.70f, 34.73f},
    {-1.60f, 34.17f},
    {-1.50f, 34.90f},
    {-1.40f, 33.87f},
    {-1.30f, 35.72f},
    {-1.20f, 33.03f},
    {-1.10f, 34.28f},
    {-1.00f, 33.17f},
    {-0.90f, 34.50f},
    {-0.80f, 34.02f},
    {-0.70f, 35.33f},
    {-0.60f, 33.80f},
    {-0.50f, 34.52f},
    {-0.40f, 33.89f},
    {-0.30f, 34.17f},
    {-0.20f, 34.31f},
    {-0.10f, 34.52f},
    {0.00f, 33.81f},
    {0.10f, 33.83f},
    {0.20f, 33.36f},
    {0.30f, 34.08f},
    {0.40f, 34.67f},
    {0.50f, 32.65f},
    {0.60f, 33.81f},
    {0.70f, 34.11f},
    {0.80f, 34.76f},
    {0.90f, 34.16f},
    {1.00f, 33.28f},
    {1.10f, 35.20f},
    {1.20f, 30.87f},
    {1.30f, 33.89f},
    {1.40f, 32.89f},
    {1.50f, 34.42f},
    {1.60f, 34.34f},
    {1.70f, 34.18f},
    {1.80f, 33.19f},
    {1.90f, 32.18f},
    {2.00f, 34.77f},
    {2.10f, 33.97f},
    {2.20f, 33.08f},
    {2.30f, 33.90f},
    {2.40f, 33.66f},
    {2.50f, 33.83f},
    {2.60f, 33.71f},
    {2.70f, 33.47f},
    {2.80f, 32.92f},
    {2.90f, 33.66f},
    {3.00f, 33.51f},
    {3.10f, 32.35f},
    {3.20f, 32.82f},
    {3.30f, 32.52f},
    {3.40f, 33.89f},
    {3.50f, 33.42f},
    {3.60f, 32.83f},
    {3.70f, 32.78f},
    {3.80f, 33.17f},
    {3.90f, 33.19f},
    {4.00f, 33.14f}
};

// Bench run 4 (2026-12-13, looser belt, the belt skipped): commanded mm,
// board current over idle, HAT position and lag (validation columns).
static const float slipRun[][4] = {
    {-3.00f, 0.05f, -3.053f, 0.053f},
    {-2.90f, 0.25f, -2.926f, 0.026f},
    {-2.80f, 0.24f, -2.864f, 0.064f},
    {-2.70f, 0.18f, -2.749f, 0.049f},
    {-2.60f, 0.52f, -2.677f, 0.077f},
    {-2.50f, 0.83f, -2.579f, 0.079f},
    {-2.40f, 1.73f, -2.498f, 0.098f},
    {-2.30f, 2.70f, -2.396f, 0.096f},
    {-2.20f, 4.02f, -2.245f, 0.045f},
    {-2.10f, 5.60f, -2.202f, 0.102f},
    {-2.00f, 6.84f, -2.106f, 0.106f},
    {-1.90f, 8.47f, -1.953f, 0.053f},
    {-1.80f, 9.96f, -1.882f, 0.082f},
    {-1.70f, 13.30f, -1.749f, 0.049f},
    {-1.60f, 14.91f, -1.669f, 0.069f},
    {-1.50f, 17.40f, -1.573f, 0.073f},
    {-1.40f, 20.33f, -1.465f, 0.065f},
    {-1.30f, 22.67f, -1.395f, 0.095f},
    {-1.20f, 26.97f, -1.261f, 0.061f},
    {-1.10f, 30.53f, -1.183f, 0.083f},
    {-1.00f, 34.53f, -1.089f, 0.089f},
    {-0.90f, 34.28f, -1.016f, 0.116f},
    {-0.80f, 34.51f, -0.989f, 0.189f},
    {-0.70f, 34.10f, -0.969f, 0.269f},
    {-0.60f, 33.87f, -0.950f, 0.350f},
    {-0.50f, 33.28f, -0.930f, 0.430f},
    {-0.40f, 32.70f, -0.891f, 0.491f},
    {-0.30f, 25.61f, -0.769f, 0.469f},
    {-0.20f, 2.14f, -0.018f, -0.182f}
};

void test_bench_slip_is_found_by_board_current_and_hat() {
    Detector detector;
    Outcome outcome = Outcome::Running;
    float hatSkipAt = 1000;
    for (unsigned i = 0; i < sizeof(slipRun) / sizeof(slipRun[0]); ++i) {
        const float *row = slipRun[i];
        if (outcome == Outcome::Running) outcome = detector.update(row[0], row[1]);
        if (i > 0 && hatSkipAt > 999 &&
            belt_scan::hatSkipped(slipRun[i - 1][0], slipRun[i - 1][2], row[0], row[2], slipRun[i - 1][3], row[3]))
            hatSkipAt = row[0];
    }
    TEST_ASSERT_TRUE(outcome == Outcome::Slip);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.2f, detector.slipAtMm());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.2f, hatSkipAt);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 34.5f, detector.peak());
}

void test_bench_scan_is_held_not_slip() {
    Detector detector;
    Outcome outcome = Outcome::Running;
    float decidedAt = 0;
    for (const auto &row : bench) {
        outcome = detector.update(row[0], row[1]);
        if (outcome != Outcome::Running) {
            decidedAt = row[0];
            break;
        }
    }
    TEST_ASSERT_TRUE(outcome == Outcome::Held);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.6f, detector.contactMm());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 35.0f, detector.peak());
    // Decided about a millimetre after full output, well inside 3 s of stall.
    TEST_ASSERT_TRUE(decidedAt < 0.0f);
}

// A belt that skips: current climbs over a millimetre, drops when a tooth
// jumps, then climbs again.
void test_sawtooth_is_a_slip_at_the_drop() {
    Detector detector;
    const float rise[] = {0, 1, 3, 7, 11, 15, 19, 22, 4, 6, 10};
    Outcome outcome = Outcome::Running;
    int i = 0;
    for (; i < 11 && outcome == Outcome::Running; ++i) outcome = detector.update(-3.0f + 0.1f * i, rise[i]);
    TEST_ASSERT_TRUE(outcome == Outcome::Slip);
    TEST_ASSERT_EQUAL(9, i);  // decided at the drop
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 22.0f, detector.peak());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -2.2f, detector.slipAtMm());
}

void test_noise_at_full_output_is_not_a_slip() {
    Detector detector;
    // 35 with dips of 12 % (bench step 42 read 30.9).
    const float rise[] = {8, 20, 35, 33, 30.9f, 34, 35};
    for (int i = 0; i < 7; ++i) TEST_ASSERT_TRUE(detector.update(0.1f * i, rise[i]) != Outcome::Slip);
}

// A different board gain or motor scales the current: the decisions must
// not move (Alex, 2026-12-14). Only contact (the homing limit) is absolute.
void test_scaled_current_gives_the_same_decisions() {
    const float scales[] = {0.5f, 2.0f};
    for (float scale : scales) {
        Detector held;
        Outcome outcome = Outcome::Running;
        for (const auto &row : bench) {
            outcome = held.update(row[0], row[1] * scale);
            if (outcome != Outcome::Running) break;
        }
        TEST_ASSERT_TRUE(outcome == Outcome::Held);
        Detector slip;
        outcome = Outcome::Running;
        for (unsigned i = 0; i < sizeof(slipRun) / sizeof(slipRun[0]) && outcome == Outcome::Running; ++i)
            outcome = slip.update(slipRun[i][0], slipRun[i][1] * scale);
        TEST_ASSERT_TRUE(outcome == Outcome::Slip);
        TEST_ASSERT_FLOAT_WITHIN(0.01f, -0.2f, slip.slipAtMm());
    }
}

// A weak motor that plateaus just over the homing limit is still held.
void test_low_plateau_over_the_limit_is_held() {
    Detector detector;
    Outcome outcome = Outcome::Running;
    const float rise[] = {1, 4, 7, 9, 10, 10.1f, 9.9f, 10, 10.2f, 9.8f, 10, 10.1f, 10, 9.9f, 10, 10};
    for (int i = 0; i < 16 && outcome == Outcome::Running; ++i) outcome = detector.update(0.1f * i, rise[i]);
    TEST_ASSERT_TRUE(outcome == Outcome::Held);
}

// Still climbing: never held, however long.
void test_steady_climb_is_not_held() {
    Detector detector;
    for (int i = 0; i < 40; ++i) TEST_ASSERT_TRUE(detector.update(0.1f * i, 6.0f + 2.0f * i) == Outcome::Running);
}

// A plateau that sags (more than 20 % below its peak, not yet a slip) is
// not steady, so not held.
void test_sagging_plateau_is_not_held() {
    Detector detector;
    const float rise[] = {10, 20, 30, 30, 24, 22, 23, 22, 23, 22, 23, 22, 23};
    for (int i = 0; i < 13; ++i) TEST_ASSERT_TRUE(detector.update(0.1f * i, rise[i]) == Outcome::Running);
}

void test_small_wobble_before_contact_is_ignored() {
    Detector detector;
    const float rise[] = {0.5f, 3, 1, 5, 2};
    for (int i = 0; i < 5; ++i) TEST_ASSERT_TRUE(detector.update(0.1f * i, rise[i]) == Outcome::Running);
    TEST_ASSERT_FALSE(detector.touching());
}

void test_hat_skip_is_a_forward_jump_beyond_the_command() {
    TEST_ASSERT_TRUE(belt_scan::hatSkipped(1.0f, -1.9f, 1.1f, 0.1f));
    TEST_ASSERT_FALSE(belt_scan::hatSkipped(1.0f, -1.9f, 1.1f, -1.9f));
    // Bench run 4: HAT moved 0.75 mm in a 0.1 mm step at the slip.
    TEST_ASSERT_TRUE(belt_scan::hatSkipped(-0.3f, -0.77f, -0.2f, -0.02f));
    TEST_ASSERT_FALSE(belt_scan::hatSkipped(-0.3f, -0.77f, -0.2f, -0.55f));
    // Or the lag turning negative from a loaded press.
    TEST_ASSERT_TRUE(belt_scan::hatSkipped(-0.3f, -0.77f, -0.2f, -0.55f, 0.47f, -0.05f));
    TEST_ASSERT_FALSE(belt_scan::hatSkipped(-2.9f, -3.0f, -2.8f, -2.9f, 0.1f, -0.05f));
    TEST_ASSERT_FALSE(belt_scan::hatSkipped(-3.0f, -3.1f, -2.9f, -3.0f));
}

void test_tension_from_slip_peak() {
    // Run 4: slipped at rise 34.5 against the 35.4 plateau.
    TEST_ASSERT_EQUAL(98, belt_scan::tensionPercent(34.5f));
    // Half the full supply current is about 71 % of the force.
    const float halfRise = 5.53f + 5.12f * belt_scan::estimatedAmps(belt_scan::defaultFullRise) / 2;
    TEST_ASSERT_INT_WITHIN(1, 71, belt_scan::tensionPercent(halfRise));
    TEST_ASSERT_EQUAL(0, belt_scan::tensionPercent(2.0f));
    TEST_ASSERT_EQUAL(99, belt_scan::tensionPercent(40.0f));
}

void test_homing_contact_that_reaches_the_limit_is_not_a_slip() {
    belt_scan::HomingSlipWatch watch(6.0f);
    const float readings[] = {0.5f, 0.6f, 1.0f, 4.0f, 7.0f};
    for (int i = 0; i < 5; ++i) TEST_ASSERT_FALSE(watch.update(100.0f + 0.5f * i, readings[i]));
}

void test_homing_slip_by_repeated_drops() {
    belt_scan::HomingSlipWatch watch(6.0f);
    // Rises to 4.5 (under the 6.0 limit), drops, twice.
    const float readings[] = {0.5f, 3.0f, 4.0f, 4.5f, 1.0f, 3.8f, 4.5f, 1.2f};
    bool slipped = false;
    int i = 0;
    for (; i < 8 && !slipped; ++i) slipped = watch.update(100.0f + 0.5f * i, readings[i]);
    TEST_ASSERT_TRUE(slipped);
    TEST_ASSERT_EQUAL(8, i);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.5f, watch.peak());
    // Homes on the first reading at 0.6 x the limit (4.0 at 101.0 mm).
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 101.0f, watch.contactMm());
}

// The load of a belt that skips at `peak`, a tooth every 2 mm: it climbs over
// the last 1.2 mm before each skip and is gone within 0.1 mm after it.
static float skippingBelt(float mm, float peak) {
    const float inTooth = std::fmod(mm, 2.0f);
    if (inTooth < 0.1f) return peak * (1.0f - inTooth / 0.1f);
    if (inTooth < 0.8f) return 0;
    return peak * (inTooth - 0.8f) / 1.2f;
}

// Command distance per reading at the 25 mm/s seek: the board's sensor every
// two milliseconds, the servo's readings about every 40.
constexpr float boardStepMm = 0.05f;
constexpr float servoStepMm = 1.0f;

void test_homing_slip_is_found_within_a_few_teeth_at_both_reading_rates() {
    // From 30 mm on the carriage stands at the stop and the belt skips.
    belt_scan::HomingSlipWatch board(6.0f);
    float mm = 0;
    for (; mm < 60 && !board.slipped(); mm += boardStepMm)
        board.update(mm, mm < 30 ? 0.8f : 0.8f + skippingBelt(mm, 4.4f));
    TEST_ASSERT_TRUE(board.slipped());
    TEST_ASSERT_TRUE(mm < 36.0f);

    belt_scan::HomingSlipWatch servo(1.2f);
    // Not in step with the teeth, as on a machine.
    for (mm = 0.35f; mm < 80 && !servo.slipped(); mm += servoStepMm * 0.93f)
        servo.update(mm, mm < 30 ? 0.05f : 0.05f + skippingBelt(mm, 1.1f));
    TEST_ASSERT_TRUE(servo.slipped());
    TEST_ASSERT_TRUE(mm < 60.0f);
}

void test_a_carriage_that_runs_hard_is_not_a_slipping_belt() {
    // A steady load under the limit. With the motor turning on and the
    // carriage held, a belt could not carry it for more than a tooth.
    belt_scan::HomingSlipWatch steady(6.0f);
    for (float mm = 0; mm < 300; mm += boardStepMm) TEST_ASSERT_FALSE(steady.update(mm, 4.2f));

    // One that rises and falls by a third along the rail, both fast and slow.
    for (const float waveMm : {1.3f, 2.0f, 5.0f, 40.0f}) {
        belt_scan::HomingSlipWatch rough(1.2f);
        for (float mm = 0; mm < 300; mm += boardStepMm) {
            const float load = 0.8f * (1.0f + 0.35f * std::sin(6.2832f * mm / waveMm));
            TEST_ASSERT_FALSE(rough.update(mm, load));
        }
    }

    // A tight spot on a rail that runs free otherwise.
    belt_scan::HomingSlipWatch spot(1.2f);
    for (float mm = 0; mm < 300; mm += boardStepMm)
        TEST_ASSERT_FALSE(spot.update(mm, mm > 100 && mm < 120 ? 0.9f : 0.05f));
}

void test_a_noisy_board_is_not_a_slipping_belt() {
    // Spikes of one to four readings, close together and far apart.
    for (const int every : {5, 7, 17, 40, 60, 200}) {
        for (const int length : {1, 2, 3, 4}) {
            belt_scan::HomingSlipWatch watch(6.0f);
            for (int i = 0; i < 6000; ++i)
                TEST_ASSERT_FALSE(watch.update(i * boardStepMm, i % every < length ? 5.0f : 0.3f));
        }
    }
    // Longer bursts, two to a tooth.
    belt_scan::HomingSlipWatch bursts(6.0f);
    for (int i = 0; i < 6000; ++i)
        TEST_ASSERT_FALSE(bursts.update(i * boardStepMm, i % 20 < 10 ? 5.0f : 0.3f));
}

void test_one_start_spike_is_not_a_homing_slip() {
    belt_scan::HomingSlipWatch watch(6.0f);
    const float readings[] = {4.0f, 0.5f, 0.6f, 0.5f, 0.5f, 0.6f};
    for (int i = 0; i < 6; ++i) TEST_ASSERT_FALSE(watch.update(1.0f * i, readings[i]));
}

void test_a_missing_reading_changes_nothing_for_the_homing_slip_watch() {
    belt_scan::HomingSlipWatch watch(6.0f);
    TEST_ASSERT_FALSE(watch.update(1.0f, 4.0f));
    TEST_ASSERT_FALSE(watch.update(2.0f, NAN));
    TEST_ASSERT_FALSE(watch.update(3.0f, 0.5f));
    TEST_ASSERT_FALSE(watch.update(4.0f, 4.0f));
    TEST_ASSERT_FALSE(watch.update(5.0f, NAN));
    TEST_ASSERT_TRUE(watch.update(6.0f, 0.5f));
}

void test_homing_retouch_skip() {
    // Bench, 2026-12-13: intact passes -0.1 to -0.3 mm, skips +1.3 and +1.5.
    TEST_ASSERT_FALSE(belt_scan::retouchShowsSkip(-0.3f));
    TEST_ASSERT_FALSE(belt_scan::retouchShowsSkip(-0.1f));
    TEST_ASSERT_FALSE(belt_scan::retouchShowsSkip(0.25f));  // too little for a tooth
    TEST_ASSERT_TRUE(belt_scan::retouchShowsSkip(1.3f));
    TEST_ASSERT_TRUE(belt_scan::retouchShowsSkip(1.5f));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_bench_scan_is_held_not_slip);
    RUN_TEST(test_bench_slip_is_found_by_board_current_and_hat);
    RUN_TEST(test_sawtooth_is_a_slip_at_the_drop);
    RUN_TEST(test_noise_at_full_output_is_not_a_slip);
    RUN_TEST(test_scaled_current_gives_the_same_decisions);
    RUN_TEST(test_low_plateau_over_the_limit_is_held);
    RUN_TEST(test_steady_climb_is_not_held);
    RUN_TEST(test_sagging_plateau_is_not_held);
    RUN_TEST(test_small_wobble_before_contact_is_ignored);
    RUN_TEST(test_hat_skip_is_a_forward_jump_beyond_the_command);
    RUN_TEST(test_tension_from_slip_peak);
    RUN_TEST(test_homing_contact_that_reaches_the_limit_is_not_a_slip);
    RUN_TEST(test_homing_slip_by_repeated_drops);
    RUN_TEST(test_homing_slip_is_found_within_a_few_teeth_at_both_reading_rates);
    RUN_TEST(test_a_carriage_that_runs_hard_is_not_a_slipping_belt);
    RUN_TEST(test_a_noisy_board_is_not_a_slipping_belt);
    RUN_TEST(test_one_start_spike_is_not_a_homing_slip);
    RUN_TEST(test_a_missing_reading_changes_nothing_for_the_homing_slip_watch);
    RUN_TEST(test_homing_retouch_skip);
    return UNITY_END();
}
