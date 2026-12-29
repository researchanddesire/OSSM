// Speed 0 at any point of what Stroke Engine's strokes do.

#include "ossm.h"

#include <cmath>
#include <cstdio>
#include <memory>

#include "unity.h"

void setUp() {}
void tearDown() {}

namespace {
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;
constexpr double playedMm = 60, playedSpeed = 40, bodyMm = 30;

// What the strokes are about to do when Speed 0 comes, and how long they take
// for it.
struct Moment {
    const char *what;
    double ms;
    void (*playTo)(ossm::Strokes &strokes);
};

void run(double untilMm) {
    while (ossm::carriageMm() < untilMm) ossm::runMs(1);
}

const Moment moments[] = {
    {"the next stroke", 40, [](ossm::Strokes &) { run(playedMm - 0.2); }},
    {"a remote's speed", 12,
     [](ossm::Strokes &strokes) {
         run(30);
         strokes.remoteSpeed(playedSpeed + 5);
     }},
    {"a smaller stroke", 12,
     [](ossm::Strokes &strokes) {
         run(20);
         strokes.stroke(50);
     }},
    {"the Force Limit", 60,
     [](ossm::Strokes &strokes) {
         strokes.body(bodyMm);
         run(bodyMm + 0.5);
     }},
    {"the way back from what holds it", 150,
     [](ossm::Strokes &strokes) {
         strokes.body(bodyMm);
         run(bodyMm + 0.5);
         ossm::runMs(100);
     }},
};

std::unique_ptr<ossm::Strokes> play(const Moment &moment) {
    ossm::begin();
    auto strokes = std::make_unique<ossm::Strokes>(playedMm, playedSpeed);
    moment.playTo(*strokes);
    return strokes;
}
}  // namespace

// Speed 0 at every point of the strokes' work, and again with the strokes going
// on at every point of that stop: it holds as any stop does, and nothing moves
// after it until the next speed.
void test_stop_holds_at_every_point_of_the_strokes() {
    for (const Moment &moment : moments) {
        const std::vector<int> points = play(moment)->pointsOfChanges(moment.ms);
        TEST_ASSERT_GREATER_THAN_INT_MESSAGE(10, points.size(), moment.what);
        for (const int point : points) {
            bool strokesFirst = true;
            for (int later = 0; strokesFirst; ++later) {
                char what[128];
                std::snprintf(what, sizeof what, "%s: at point %d, the strokes go on at %d", moment.what, point, later);
                const auto strokes = play(moment);
                strokes->haltAt(point);
                const double from = ossm::carriageMm();
                // From 450 mm/s, with the brake of the stroke that runs.
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(100, strokes->stop(later, strokesFirst), what);
                strokesFirst = strokesFirst || later == 0;
                const double at = ossm::carriageMm();
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(22, std::fabs(at - from), what);
                ossm::runMs(100);
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, at, ossm::carriageMm(), what);
                strokes->start(20);
                ossm::runMs(200);
                TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(1, std::fabs(ossm::carriageMm() - at), what);
            }
        }
    }
}

// At the turn the carriage stands. Speed 0 finds nothing that runs and is over
// at once, while the next stroke may already be on its way to the axis.
void test_stop_holds_while_the_carriage_stands_at_the_turn() {
    const Moment &turn = moments[0];
    int stood = 0;
    for (const int point : play(turn)->pointsOfChanges(turn.ms)) {
        const auto strokes = play(turn);
        strokes->haltAt(point);
        const double at = ossm::carriageMm();
        if (strokes->stop() > 0) continue;  // the next stroke runs
        ++stood;
        ossm::runMs(500);
        char what[32];
        std::snprintf(what, sizeof what, "at point %d", point);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, at, ossm::carriageMm(), what);
    }
    TEST_ASSERT_GREATER_THAN_INT(5, stood);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_stop_holds_at_every_point_of_the_strokes);
    RUN_TEST(test_stop_holds_while_the_carriage_stands_at_the_turn);
    return UNITY_END();
}
