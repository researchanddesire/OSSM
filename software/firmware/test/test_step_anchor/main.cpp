#include <unity.h>
#include <climits>
#include <initializer_list>

#include "step_anchor.h"

using step_anchor::Decision;
using step_anchor::Inputs;

void setUp(void) {}
void tearDown(void) {}

namespace {

// 32768 encoder counts over 800 STEP pulses per revolution.
constexpr double countsPerPulse = 40.96;

// A homed shaft at rest, 100 pulses into its 4000-pulse travel, where the
// count also says it is.
Inputs atRest() {
    Inputs in;
    in.reference.valid = true;
    in.reference.continuity = 7;
    in.reference.homeCounts = 5000;
    in.reference.encoderToNative = 1;
    in.sampleFresh = true;
    in.sampleContinuity = 7;
    in.sampleCounts = 5000 - 4096;  // native -100
    in.settled = true;
    in.pulsesIdle = true;
    in.nativeSteps = -100;
    in.travelSteps = 4000;
    in.toleranceSteps = 10;
    return in;
}

void assertDecision(Decision expected, const Inputs &in) {
    TEST_ASSERT_EQUAL(static_cast<int>(expected),
                      static_cast<int>(step_anchor::decide(in, countsPerPulse).decision));
}

}  // namespace

void test_measured_steps_follow_polarity_and_encoder_wrap(void) {
    step_anchor::Reference reference;
    reference.homeCounts = INT32_MAX - 2047;
    reference.encoderToNative = 1;
    // 4096 counts forward through the signed counter's wrap.
    TEST_ASSERT_EQUAL_INT32(100, step_anchor::measuredSteps(reference, INT32_MIN + 2048, countsPerPulse));
    reference.encoderToNative = -1;
    TEST_ASSERT_EQUAL_INT32(-100, step_anchor::measuredSteps(reference, INT32_MIN + 2048, countsPerPulse));
}

void test_agreeing_count_is_kept(void) {
    auto in = atRest();
    assertDecision(Decision::Keep, in);
    in.nativeSteps = -110;  // within tolerance
    assertDecision(Decision::Keep, in);
    TEST_ASSERT_EQUAL_INT32(-110, step_anchor::decide(in, countsPerPulse).nativeSteps);
}

void test_drifted_count_is_reanchored_to_the_encoder(void) {
    auto in = atRest();
    in.nativeSteps = -300;  // missed steps
    const auto result = step_anchor::decide(in, countsPerPulse);
    TEST_ASSERT_EQUAL(static_cast<int>(Decision::Reanchor), static_cast<int>(result.decision));
    TEST_ASSERT_EQUAL_INT32(-100, result.nativeSteps);
}

void test_untrusted_count_is_always_reanchored_when_the_encoder_is_usable(void) {
    auto in = atRest();
    in.countTrusted = false;
    const auto result = step_anchor::decide(in, countsPerPulse);
    TEST_ASSERT_EQUAL(static_cast<int>(Decision::Reanchor), static_cast<int>(result.decision));
    TEST_ASSERT_EQUAL_INT32(-100, result.nativeSteps);
}

void test_reanchor_needs_rest_idle_pulses_fresh_sample_and_same_epoch(void) {
    for (int broken = 0; broken < 6; ++broken) {
        auto in = atRest();
        in.nativeSteps = -300;
        switch (broken) {
            case 0: in.settled = false; break;
            case 1: in.pulsesIdle = false; break;
            case 2: in.sampleFresh = false; break;
            case 3: in.sampleContinuity = 8; break;
            case 4: in.reference.valid = false; break;
            default: in.reference.encoderToNative = 0; break;
        }
        // A trusted count stands; a lost one needs a new home.
        assertDecision(Decision::Keep, in);
        in.countTrusted = false;
        assertDecision(Decision::Rehome, in);
    }
}

void test_encoder_outside_the_homed_travel_is_not_believed(void) {
    for (const int32_t native : {50, -4100}) {
        auto in = atRest();
        in.sampleCounts = in.reference.homeCounts + static_cast<int32_t>(native * countsPerPulse);
        in.nativeSteps = -100;
        assertDecision(Decision::Keep, in);
        in.countTrusted = false;
        assertDecision(Decision::Rehome, in);
    }
    auto edge = atRest();
    edge.sampleCounts = edge.reference.homeCounts - static_cast<int32_t>(4000 * countsPerPulse);
    edge.countTrusted = false;
    assertDecision(Decision::Reanchor, edge);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_measured_steps_follow_polarity_and_encoder_wrap);
    RUN_TEST(test_agreeing_count_is_kept);
    RUN_TEST(test_drifted_count_is_reanchored_to_the_encoder);
    RUN_TEST(test_untrusted_count_is_always_reanchored_when_the_encoder_is_usable);
    RUN_TEST(test_reanchor_needs_rest_idle_pulses_fresh_sample_and_same_epoch);
    RUN_TEST(test_encoder_outside_the_homed_travel_is_not_believed);
    return UNITY_END();
}
