#include "mode.h"

#include <algorithm>
#include <cmath>

#include "unity.h"

namespace {
// With a remote connected, the play loop looks at the settings every 100 ms.
constexpr int passMs = 100;
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;

// Between two passes of the play loop somebody changes `setting` a little, so
// that each of them has something to set. One of them waits for the strokes,
// which brake at a body: `setting` goes on to `then` in that moment, and what
// held the carriage gives way. Where the carriage goes from 3 s after that.
struct Way {
    bool waited = false;
    double least = 1e9, most = -1e9;
};
Way change(float &setting, float a, float b, float then, StrokePatterns pattern = StrokePatterns::SimpleStroke) {
    Way way;
    int ms = 0, since = 0;
    ossm::playStrokeEngine([&](bool loopWaits) {
        if (++ms == 1) {  // a mode starts at Speed 0 and with Simple Stroke
            settings.speed = 40;
            settings.pattern = pattern;
        }
        if (!way.waited) {
            setting = ms / passMs % 2 ? b : a;
            if (!loopWaits) return ms < 120000;
            way.waited = true;
            setting = then;
            ossm::bodyGivesWay();
        }
        if (++since > 3000) {
            way.least = std::min(way.least, ossm::carriageMm());
            way.most = std::max(way.most, ossm::carriageMm());
        }
        return since < 8000;
    });
    TEST_ASSERT_TRUE(way.waited);
    return way;
}
}  // namespace

void setUp() {
    settings = {};
    settings.stroke = settings.depth = 100;
    settings.sensation = 50;
}
void tearDown() {}

void test_speed_0_counts_while_the_strokes_brake() {
    const Way way = change(settings.speed, 40, 45, 0);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, way.least, way.most);
}

void test_speed_counts_while_the_strokes_brake() {
    // It crawls: a few mm in these 5 s.
    const Way way = change(settings.speed, 40, 45, 0.4f);
    TEST_ASSERT_LESS_THAN_DOUBLE(10, way.most - way.least);
    TEST_ASSERT_GREATER_THAN_DOUBLE(1, way.most - way.least);
}

void test_depth_counts_while_the_strokes_brake() {
    const Way way = change(settings.depth, 100, 90, 50);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0, way.least);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0.5 * ossm::travelMm, way.most);
}

void test_stroke_counts_while_the_strokes_brake() {
    const Way way = change(settings.stroke, 100, 90, 40);
    TEST_ASSERT_DOUBLE_WITHIN(1, ossm::farEndMm - 0.4 * ossm::travelMm, way.least);
    TEST_ASSERT_DOUBLE_WITHIN(1, ossm::farEndMm, way.most);
}

// Insist's strokes get shorter with it, at the far end.
void test_sensation_counts_while_the_strokes_brake() {
    const Way way = change(settings.sensation, 50, 52, 90, StrokePatterns::Insist);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0.8 * ossm::farEndMm, way.least);
    TEST_ASSERT_DOUBLE_WITHIN(1, ossm::farEndMm, way.most);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_speed_0_counts_while_the_strokes_brake);
    RUN_TEST(test_speed_counts_while_the_strokes_brake);
    RUN_TEST(test_depth_counts_while_the_strokes_brake);
    RUN_TEST(test_stroke_counts_while_the_strokes_brake);
    RUN_TEST(test_sensation_counts_while_the_strokes_brake);
    return UNITY_END();
}
