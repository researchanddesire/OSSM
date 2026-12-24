// The deepest point in Simple Penetration, with its real loop. mode.h and
// mode.cpp are the ones of test_simple_penetration.

#include "mode.h"

#include <algorithm>
#include <cstdio>

#include "ossm/state/settings.h"
#include "unity.h"

void setUp() {}
void tearDown() {}

namespace {
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;
constexpr double railMm = 160;

// As DrawnWindowEdit::set hands over the deepest point.
void setDeepest(float percent) {
    settings.gradualTravel = true;
    settings.stroke = percent;
}

// Ends at the retracted end, where the next session has to begin.
struct Mode : ossm::SimplePenetration {
    explicit Mode(float stroke) : SimplePenetration(railMm) { settings.stroke = stroke; }
    ~Mode() {
        settings.stroke = 0;
        speed(100);
        ossm::runMs(5000);
    }
};

double deepestIn(double ms) {
    double most = 0;
    for (double t = 0; t < ms; ++t) {
        ossm::runMs(1);
        most = std::max(most, ossm::outMm());
    }
    return most;
}
}  // namespace

// From 20 % to 90 % of the rail: 112 mm, at 100 mm a second at most. The change
// comes at any place of a stroke.
void test_a_deeper_point_comes_bit_by_bit() {
    for (double speed : {5.0, 20.0, 60.0, 100.0}) {
        for (int at : {0, 37, 110, 263, 412}) {
            Mode mode(20);
            mode.speed(speed);
            TEST_ASSERT_DOUBLE_WITHIN(oneStep, 32, deepestIn(20000 / speed + 1000));
            ossm::runMs(at);
            setDeepest(90);
            char what[80];
            for (int t = 0; t < 40000 / speed + 4000; ++t) {
                ossm::runMs(1);
                std::snprintf(what, sizeof what, "Speed %.0f, set after %d ms, %d ms later", speed, at, t);
                // The first step of a change may be a whole 100 ms.
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(32 + 10 + 0.1 * (t + 1) + oneStep, ossm::outMm(), what);
            }
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 144, deepestIn(40000 / speed), what);
        }
    }
}

// Less deep counts from the next stroke on, as before.
void test_a_nearer_point_counts_with_the_next_stroke() {
    Mode mode(90);
    mode.speed(40);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 144, deepestIn(3000));
    setDeepest(20);
    deepestIn(1200);  // the stroke on its way
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 32, deepestIn(3000));
}

// Nobody who doesn't use the points sees a difference.
void test_stroke_still_counts_with_the_next_stroke() {
    Mode mode(20);
    mode.speed(100);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 32, deepestIn(2000));
    settings.stroke = 90;
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 144, deepestIn(600));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_deeper_point_comes_bit_by_bit);
    RUN_TEST(test_a_nearer_point_counts_with_the_next_stroke);
    RUN_TEST(test_stroke_still_counts_with_the_next_stroke);
    return UNITY_END();
}
