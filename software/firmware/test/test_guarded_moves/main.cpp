#include "ossm.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>

#include "../../src/services/leadLimit.h"
#include "force_limit_logic.h"
#include "unity.h"

void setUp() {}
void tearDown() {}

namespace {
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;

int32_t steps(double mm) { return static_cast<int32_t>(std::lround(mm * ossm::stepsPerMm)); }

// How far past `endMm` the carriage gets within `ms`.
double pastMm(double endMm, double ms) {
    double past = 0;
    for (double t = 0; t < ms; t += 1) {
        ossm::runMs(1);
        past = std::max(past, ossm::carriageMm() - endMm);
    }
    return past;
}

// How long the carriage takes for its first 5 mm, from its first step on.
double msForFiveMm() {
    const double from = ossm::carriageMm();
    double ms = 0;
    for (double gone = 0; gone < 5 && ms < 5000; gone = std::fabs(ossm::carriageMm() - from)) {
        ossm::runMs(0.1);
        if (gone > 0) ms += 0.1;
    }
    return ms;
}

// ...and how long it should at `acceleration` mm/s²: 100 steps, less the first.
double msOfRamp(double acceleration) {
    const double firstStep = std::sqrt(2 / (acceleration * ossm::stepsPerMm));
    return 1000 * firstStep * (std::sqrt(100.0) - 1);
}

struct Range {
    double least = 0, most = 0;
};
// A remote owns the speed: its stroke is applied again ten times a second.
template <class Change>
Range playStrokes(double mm, double speed, double ms, Change change) {
    ossm::begin();
    ossm::Strokes strokes(mm, speed);
    Range seen;
    for (int t = 0; t < ms; ++t) {
        change(t, speed);
        if (t % 100 == 50) strokes.remoteSpeed(speed);
        ossm::runMs(1);
        seen.least = std::min(seen.least, ossm::carriageMm());
        seen.most = std::max(seen.most, ossm::carriageMm());
    }
    return seen;
}
}  // namespace

// ------------------------------------------- a running move keeps its brake

// An app asks for a point. On the way the supply peaks, the protection takes
// its share down, and the app's next point goes the same way.
void test_streamed_point_is_not_run_past_when_the_share_drops_on_the_way() {
    for (double way : {40.0, 80.0, 150.0}) {
        for (double timeMs : {200.0, 300.0, 500.0}) {
            if (2 * way / (timeMs / 1000) > 1000) continue;
            for (double share : {0.9, 0.7, 0.4}) {
                for (double part = 0.1; part < 1.0; part += 0.1) {
                    ossm::begin();
                    ossm::streamTo(way, timeMs);
                    ossm::runMs(timeMs * part);
                    ossm::protect(static_cast<float>(share));
                    ossm::streamTo(way, timeMs);
                    char what[96];
                    std::snprintf(what, sizeof what, "%.0f mm in %.0f ms, share %.1f from %.0f %% on", way, timeMs,
                                  share, part * 100);
                    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(oneStep, pastMm(way, 2000), what);
                    TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(way, ossm::carriageMm(), what);
                }
            }
        }
    }
}

void test_stroke_is_not_run_past_when_the_share_drops_on_the_way() {
    for (double speed : {20.0, 50.0, 100.0}) {
        for (double share : {0.7, 0.4}) {
            for (int at = 5; at < 400; at += 23) {
                const Range seen = playStrokes(80, speed, 3000, [&](int t, double &) {
                    if (t == at) ossm::protect(static_cast<float>(share));
                });
                char what[96];
                std::snprintf(what, sizeof what, "Speed %.0f, share %.1f after %d ms", speed, share, at);
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(80 + oneStep, seen.most, what);
                TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(79, seen.most, what);
                TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(-oneStep, seen.least, what);
            }
        }
    }
}

// The protection's share and speed ceiling and the remote's speed all change
// at any moment.
void test_strokes_stay_in_place_whatever_changes_on_the_way() {
    std::mt19937 random(20261223);
    const auto pick = [&](double from, double to) { return std::uniform_real_distribution<double>(from, to)(random); };
    for (int run = 0; run < 60; ++run) {
        const Range seen = playStrokes(80, pick(5, 100), 6000, [&](int, double &speed) {
            if (pick(0, 1) < 0.01) ossm::protect(static_cast<float>(pick(0.4, 1)), pick(0, 1) < 0.5 ? pick(200, 900) : 0);
            if (pick(0, 1) < 0.003) speed = pick(3, 100);
        });
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(80 + oneStep, seen.most);
        TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(-oneStep, seen.least);
    }
}

// The way back from the Force Limit gets a new target on the way, but no new
// speed or acceleration.
void test_move_that_only_gets_another_target_keeps_its_brake() {
    for (double share : {0.7, 0.4}) {
        for (double at = 10; at < 400; at += 30) {
            MotionAxis &axis = ossm::begin();
            axis.setSpeedInHz(steps(400));
            axis.setAcceleration(steps(4000));
            axis.moveTo(steps(100));
            ossm::runMs(at);
            ossm::protect(static_cast<float>(share));
            axis.moveTo(steps(100.5));
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(oneStep, pastMm(100.5, 2000));
        }
    }
}

// Warm Up's lead limit slows the pulses and lets them go again.
void test_lead_limit_does_not_bring_a_softer_brake() {
    for (double at = 20; at < 200; at += 20) {
        MotionAxis &axis = ossm::begin();
        axis.setSpeedInHz(steps(600));
        axis.setAcceleration(steps(8000));
        axis.moveTo(steps(100));
        ossm::runMs(at);
        ossm::protect(0.4f);
        axis.setAcceleration(steps(8000));
        ossm::leadLimit(200);
        ossm::runMs(15);
        ossm::leadLimit(0);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(oneStep, pastMm(100, 2000));
    }
}

// --------------------------------- the next move from rest is the softer one

void test_next_move_from_rest_is_softer() {
    MotionAxis &axis = ossm::begin();
    axis.setSpeedInHz(steps(1000));
    axis.setAcceleration(steps(4000));
    axis.moveTo(steps(100));
    TEST_ASSERT_DOUBLE_WITHIN(2, msOfRamp(4000), msForFiveMm());
    ossm::protect(0.4f);
    // The knob moves in the middle of the stroke, as in Simple Penetration,
    // which then only sends targets.
    axis.setAcceleration(steps(4000));
    ossm::runMs(1000);
    axis.moveTo(steps(0));
    TEST_ASSERT_DOUBLE_WITHIN(2, msOfRamp(4000 * 0.4), msForFiveMm());
    ossm::runMs(1000);
    ossm::protect(1);
    axis.moveTo(steps(100));
    TEST_ASSERT_DOUBLE_WITHIN(2, msOfRamp(4000), msForFiveMm());
}

// ------------------------------------- a move that is slowed is reported

namespace {
// From rest to rest, in ms.
int msOfMove(double mm, double mmS, double mmS2, double ceilingMmS) {
    MotionAxis &axis = ossm::begin();
    ossm::protect(1, ceilingMmS);
    axis.setSpeedInHz(steps(mmS));
    axis.setAcceleration(steps(mmS2));
    axis.moveTo(steps(mm));
    int ms = 0;
    for (; axis.isRunning() && ms < 20000; ++ms) ossm::runMs(1);
    return ms;
}
}  // namespace

// The play screen says "slowed" for these moves, so the word is only true if
// the ceiling makes them take longer. A short stroke never gets up to its
// speed, and a ceiling above that changes nothing.
void test_a_move_is_reported_as_slowed_when_the_ceiling_makes_it_longer() {
    int longer = 0, same = 0;
    for (double mm : {5., 10., 20., 40., 80., 160.}) {
        for (double mmS2 : {2000., 10000., 50000.}) {
            for (double mmS : {100., 300., 600., 1000.}) {
                for (double ceiling : {300., 500., 883.}) {
                    const int free = msOfMove(mm, mmS, mmS2, 0);
                    const int before = ossm::slowedMoves();
                    const int held = msOfMove(mm, mmS, mmS2, ceiling);
                    const bool reported = ossm::slowedMoves() != before;
                    // Between the two, the ceiling costs less than the ramp's
                    // own rounding.
                    if (held > free + 2) {
                        TEST_ASSERT_TRUE(reported);
                        ++longer;
                    } else if (reported) {
                        TEST_ASSERT_LESS_THAN_DOUBLE(std::sqrt(mm * mmS2) * 1.001, ceiling);
                    } else {
                        TEST_ASSERT_INT_WITHIN(1, free, held);
                        ++same;
                    }
                }
            }
        }
    }
    TEST_ASSERT_GREATER_THAN_INT(40, longer);
    TEST_ASSERT_GREATER_THAN_INT(80, same);
}

// Strokes: every one while the ceiling holds, none after it has let go.
void test_strokes_are_reported_while_the_ceiling_holds_them() {
    ossm::begin();
    ossm::Strokes strokes(100, 60);
    const auto reported = [](double ms) {
        const int before = ossm::slowedMoves();
        ossm::runMs(ms);
        return ossm::slowedMoves() - before;
    };
    TEST_ASSERT_EQUAL_INT(0, reported(3000));
    ossm::protect(1, 300);
    TEST_ASSERT_GREATER_THAN_INT(4, reported(3000));
    ossm::protect(1, 0);
    reported(1000);  // the stroke that was under way
    TEST_ASSERT_EQUAL_INT(0, reported(3000));
}

// ------------------------------------------------- the Force Limit's brake

void test_force_limits_brake_is_never_softened() {
    double way[2];
    for (int softened = 0; softened < 2; ++softened) {
        MotionAxis &axis = ossm::begin();
        axis.setSpeedInHz(steps(500));
        axis.setAcceleration(steps(4000));
        axis.moveTo(steps(150));
        ossm::runMs(200);
        if (softened) ossm::protect(0.4f);
        const double from = ossm::carriageMm();
        force_limit::endStroke(axis, steps(50000), 0, nullptr, [] { ossm::runMs(1); return true; });
        way[softened] = ossm::carriageMm() - from;
        // The stroke's own acceleration is back, softened, for the next move.
        TEST_ASSERT_EQUAL_UINT32(steps(4000), axis.getAcceleration());
        axis.moveTo(0);
        TEST_ASSERT_DOUBLE_WITHIN(2, msOfRamp(4000 * (softened ? 0.4 : 1)), msForFiveMm());
    }
    TEST_ASSERT_LESS_THAN_DOUBLE(20, way[0]);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, way[0], way[1]);
}

// ---------------------------- Speed 0 at any point of what the strokes do

namespace {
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
    {"the next stroke", 12, [](ossm::Strokes &strokes) { run(playedMm - 0.2); }},
    {"a remote's speed", 4,
     [](ossm::Strokes &strokes) {
         run(30);
         strokes.remoteSpeed(playedSpeed + 5);
     }},
    {"the Force Limit", 60,
     [](ossm::Strokes &strokes) {
         strokes.body(bodyMm);
         run(bodyMm + 0.5);
     }},
    {"what holds the carriage gives way", 12,
     [](ossm::Strokes &strokes) {
         strokes.body(bodyMm);
         run(bodyMm + 0.5);
         ossm::runMs(45);
         strokes.body(1000);
     }},
    {"the way back from what holds it", 60,
     [](ossm::Strokes &strokes) {
         strokes.body(bodyMm);
         run(bodyMm + 0.5);
         ossm::runMs(100);
     }},
};
const Moment &forceLimitEndsAStroke = moments[2];

std::unique_ptr<ossm::Strokes> play(const Moment &moment, bool warmUp) {
    ossm::begin();
    if (warmUp) {
        ossm::warmUp(true, 10 * playedSpeed);
        ossm::keepLooking();
    }
    auto strokes = std::make_unique<ossm::Strokes>(playedMm, playedSpeed);
    moment.playTo(*strokes);
    return strokes;
}

// Speed 0 at every point of the strokes' work in that moment, and again with the
// strokes going on at every point of that stop. Each time `then` gets the
// strokes, how long the stop took and how far the carriage went in it.
struct Stop {
    ossm::Strokes &strokes;
    double ms, mm;
    const char *what;
};
void stopEverywhereIn(const Moment &moment, bool warmUp, void (*then)(const Stop &)) {
    const std::vector<int> points = play(moment, warmUp)->pointsOfChanges(moment.ms);
    TEST_ASSERT_GREATER_THAN_INT_MESSAGE(10, points.size(), moment.what);
    for (const int point : points) {
        bool strokesFirst = true;
        for (int later = 0; strokesFirst; ++later) {
            char what[128];
            std::snprintf(what, sizeof what, "%s: at point %d, the strokes go on at %d", moment.what, point, later);
            const auto strokes = play(moment, warmUp);
            strokes->haltAt(point);
            const double from = ossm::carriageMm();
            const double ms = strokes->stop(later, strokesFirst);
            strokesFirst = strokesFirst || later == 0;
            then({*strokes, ms, std::fabs(ossm::carriageMm() - from), what});
        }
    }
}

// The stop holds as any other does, and nothing moves after it until the next
// speed.
void stopAtEveryPoint(bool warmUp) {
    for (const Moment &moment : moments) stopEverywhereIn(moment, warmUp, [](const Stop &stop) {
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(220, stop.ms, stop.what);
        // From 450 mm/s, in 0.2 s at most.
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(48, stop.mm, stop.what);
        const double at = ossm::carriageMm();
        ossm::runMs(100);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, at, ossm::carriageMm(), stop.what);
        stop.strokes.start(20);
        ossm::runMs(200);
        TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(1, std::fabs(ossm::carriageMm() - at), stop.what);
    });
}
}  // namespace

void test_stop_holds_at_every_point_of_the_strokes() { stopAtEveryPoint(false); }
void test_stop_holds_at_every_point_of_the_strokes_in_warm_up() { stopAtEveryPoint(true); }

// The Force Limit ends a stroke with a harder brake than the stroke's own. That
// one is over with the stroke, also when Speed 0 comes during it.
void test_strokes_after_a_stop_have_their_own_brake() {
    static double own;
    play(moments[0], false);  // strokes without a body
    own = ossm::brake();
    TEST_ASSERT_GREATER_THAN_DOUBLE(1000, own);
    stopEverywhereIn(forceLimitEndsAStroke, false, [](const Stop &stop) {
        ossm::runMs(100);
        stop.strokes.start(20);
        for (int ms = 0; ms < 300; ++ms) {
            ossm::runMs(1);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(1.01 * own, ossm::brake(), stop.what);
        }
    });
}

// At the turn the carriage stands. Speed 0 finds nothing that runs and is over
// at once, while the next stroke may already be on its way to the axis.
void test_stop_holds_while_the_carriage_stands_at_the_turn() {
    const Moment &turn = moments[0];
    for (bool warmUp : {false, true}) {
        int stood = 0;
        for (const int point : play(turn, warmUp)->pointsOfChanges(turn.ms)) {
            const auto strokes = play(turn, warmUp);
            strokes->haltAt(point);
            const double at = ossm::carriageMm();
            if (strokes->stop() > 0) continue;  // the next stroke runs
            ++stood;
            ossm::runMs(500);
            char what[48];
            std::snprintf(what, sizeof what, "Warm Up %d, at point %d", warmUp, point);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, at, ossm::carriageMm(), what);
        }
        TEST_ASSERT_GREATER_THAN_INT(10, stood);
    }
}

// ---------------------------------------- Warm Up's lead limit, and its end

namespace {
// A long move at 100 mm/s, in any mode but Warm Up.
MotionAxis &longMove() {
    MotionAxis &axis = ossm::begin();
    ossm::lookAtLead();  // ends what an earlier test left
    axis.setSpeedInHz(steps(100));
    axis.setAcceleration(steps(4000));
    axis.moveTo(steps(2000));
    return axis;
}

// The Force Limit looks every 5 ms. How many of these looks had work to do.
int lookFor(double ms) {
    int busy = 0;
    for (double t = 0; t < ms; t += 5) {
        ossm::runMs(5);
        busy += ossm::lookAtLead();
    }
    return busy;
}

double speedMmS() {
    const double from = ossm::carriageMm();
    lookFor(100);
    return (ossm::carriageMm() - from) * 10;
}
}  // namespace

void test_lead_limit_has_no_work_outside_warm_up() {
    longMove();
    ossm::warmUp(false, 20);
    TEST_ASSERT_EQUAL_INT(0, lookFor(5000));
    TEST_ASSERT_DOUBLE_WITHIN(1, 100, speedMmS());
}

void test_lead_limit_slows_the_pulses_in_warm_up_and_ends_with_it() {
    longMove();
    ossm::warmUp(true);
    TEST_ASSERT_EQUAL_INT(600, lookFor(3000));
    TEST_ASSERT_DOUBLE_WITHIN(1, 100, speedMmS());
    ossm::warmUp(true, 20);  // a body gives way
    lookFor(2000);
    TEST_ASSERT_LESS_THAN_DOUBLE(30, speedMmS());
    ossm::warmUp(false, 20);
    TEST_ASSERT_EQUAL_INT(1, lookFor(1000));
    TEST_ASSERT_DOUBLE_WITHIN(1, 100, speedMmS());
    // A mode that was just setting its speed puts the limit on once more.
    ossm::leadLimit(30);
    TEST_ASSERT_EQUAL_INT(1, lookFor(1000));
    TEST_ASSERT_DOUBLE_WITHIN(1, 100, speedMmS());
}

// `lead` still shows a session's record after it, and nothing that has ended.
void test_lead_record_stays_until_reset_and_a_new_session_learns_afresh() {
    longMove();
    ossm::warmUp(true, 95);
    lookFor(2500);
    ossm::warmUp(true, 20);
    lookFor(1000);
    TEST_ASSERT_TRUE(leadLimit::status().governing);
    ossm::warmUp(false);
    lookFor(5);
    const auto after = leadLimit::status();
    TEST_ASSERT_FALSE(after.active || after.governing);
    TEST_ASSERT_EQUAL_UINT32(0, after.sequence);  // the stream has stopped
    TEST_ASSERT_GREATER_THAN_FLOAT(1, after.freeLeadMm);
    TEST_ASSERT_GREATER_THAN_FLOAT(4, after.peakLeadMm);
    TEST_ASSERT_GREATER_THAN_UINT32(0, after.engagements);
    leadLimit::consoleCommand("lead reset");
    TEST_ASSERT_EQUAL_INT(1, lookFor(100));
    TEST_ASSERT_EQUAL_UINT32(0, leadLimit::status().engagements);
    TEST_ASSERT_EQUAL_FLOAT(0, leadLimit::status().peakLeadMm);
    ossm::warmUp(true, 95);
    lookFor(5);
    TEST_ASSERT_EQUAL_FLOAT(0, leadLimit::status().freeLeadMm);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_streamed_point_is_not_run_past_when_the_share_drops_on_the_way);
    RUN_TEST(test_stroke_is_not_run_past_when_the_share_drops_on_the_way);
    RUN_TEST(test_strokes_stay_in_place_whatever_changes_on_the_way);
    RUN_TEST(test_move_that_only_gets_another_target_keeps_its_brake);
    RUN_TEST(test_lead_limit_does_not_bring_a_softer_brake);
    RUN_TEST(test_next_move_from_rest_is_softer);
    RUN_TEST(test_a_move_is_reported_as_slowed_when_the_ceiling_makes_it_longer);
    RUN_TEST(test_strokes_are_reported_while_the_ceiling_holds_them);
    RUN_TEST(test_force_limits_brake_is_never_softened);
    RUN_TEST(test_stop_holds_at_every_point_of_the_strokes);
    RUN_TEST(test_stop_holds_at_every_point_of_the_strokes_in_warm_up);
    RUN_TEST(test_strokes_after_a_stop_have_their_own_brake);
    RUN_TEST(test_stop_holds_while_the_carriage_stands_at_the_turn);
    RUN_TEST(test_lead_limit_has_no_work_outside_warm_up);
    RUN_TEST(test_lead_limit_slows_the_pulses_in_warm_up_and_ends_with_it);
    RUN_TEST(test_lead_record_stays_until_reset_and_a_new_session_learns_afresh);
    return UNITY_END();
}
