#include <unity.h>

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
    TEST_ASSERT_FALSE(belt_scan::hatSkipped(-3.0f, -3.1f, -2.9f, -3.0f));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_bench_scan_is_held_not_slip);
    RUN_TEST(test_sawtooth_is_a_slip_at_the_drop);
    RUN_TEST(test_noise_at_full_output_is_not_a_slip);
    RUN_TEST(test_small_wobble_before_contact_is_ignored);
    RUN_TEST(test_hat_skip_is_a_forward_jump_beyond_the_command);
    return UNITY_END();
}
