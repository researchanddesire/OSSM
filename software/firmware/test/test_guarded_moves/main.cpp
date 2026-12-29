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

// Speed 0 at any moment of a fast stroke, then a low speed.
void test_first_stroke_after_a_stop_is_as_soft_as_its_own_speed() {
    int tried = 0;
    for (double at = 300; at < 1000; at += 35) {
        ossm::begin();
        ossm::Strokes strokes(80, 100);
        ossm::runMs(at);
        strokes.stop();
        // From here the first stroke, back to 0, reaches its full speed.
        if (ossm::carriageMm() < 40) continue;
        ++tried;
        strokes.start(20);
        // Speed 20 is 200 mm/s: over 80 mm in thirds of 0.2 s.
        TEST_ASSERT_DOUBLE_WITHIN(4, msOfRamp(1000), msForFiveMm());
    }
    TEST_ASSERT_GREATER_THAN_INT(5, tried);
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

// ------------------------------------------------------------- Speed 0

// The carriage stands within 0.2 s. Where the stroke's own brake is shorter
// than that, it stays.
void test_stop_is_short_at_every_speed() {
    constexpr double mm = 160;
    for (double speed : {1.0, 3.0, 10.0, 20.0, 40.0, 70.0, 100.0}) {
        const double mmS = 10 * speed;
        const double seconds = std::min(0.2, mm / 2 / mmS);
        for (double part : {0.1, 0.3, 0.5, 0.7, 0.9}) {
            char what[64];
            std::snprintf(what, sizeof what, "Speed %.0f, at %.0f %% of the stroke", speed, part * 100);
            ossm::begin();
            ossm::Strokes strokes(mm, speed);
            while (ossm::carriageMm() < mm * part) ossm::runMs(1);
            const double from = ossm::carriageMm();
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(1000 * seconds + 20, strokes.stop(), what);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(mmS * (seconds / 2 + 0.02) + oneStep,
                                                     ossm::carriageMm() - from, what);
            const double at = ossm::carriageMm();
            ossm::runMs(500);
            TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(at, ossm::carriageMm(), what);
        }
    }
}

// Near the over-voltage alarm the drive guard softens every brake.
void test_stop_takes_the_drive_guards_share() {
    ossm::begin();
    ossm::protect(0.4f);
    ossm::Strokes strokes(160, 10);
    while (ossm::carriageMm() < 80) ossm::runMs(1);
    TEST_ASSERT_DOUBLE_WITHIN(20, 200 / 0.4, strokes.stop());
}

void test_stroke_after_a_stop_starts_as_gently_as_the_ones_before() {
    ossm::begin();
    ossm::Strokes strokes(80, 10);
    while (ossm::carriageMm() < 60) ossm::runMs(1);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(220, strokes.stop());
    strokes.start(10);
    // Speed 10 is 100 mm/s: over 80 mm in thirds of 0.4 s.
    TEST_ASSERT_DOUBLE_WITHIN(10, msOfRamp(250), msForFiveMm());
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
    double mm = playedMm, speed = playedSpeed;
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
    {"a smaller depth", 4,
     [](ossm::Strokes &strokes) {
         run(20);
         strokes.depth(50);
     }},
    {"a smaller depth, too late for it", 4,
     [](ossm::Strokes &strokes) {
         run(40);
         strokes.depth(40);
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
    // Strokes this slow brake for longer than a stop may take.
    {"a remote's speed on a slow stroke", 4,
     [](ossm::Strokes &strokes) {
         run(70);
         strokes.remoteSpeed(15);
     },
     160, 10},
};

std::unique_ptr<ossm::Strokes> play(const Moment &moment, bool warmUp) {
    ossm::begin();
    if (warmUp) {
        ossm::warmUp(true, 10 * playedSpeed);
        ossm::keepLooking();
    }
    auto strokes = std::make_unique<ossm::Strokes>(moment.mm, moment.speed);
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

// The Force Limit ends a stroke with a harder brake than the stroke's own, and
// a stop may need one as well. Both are over with that stroke.
void test_strokes_after_a_stop_have_their_own_brake() {
    static double own;
    play(moments[0], false);  // strokes without a body
    own = ossm::brake();
    TEST_ASSERT_GREATER_THAN_DOUBLE(1000, own);
    for (const Moment &moment : moments) stopEverywhereIn(moment, false, [](const Stop &stop) {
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

// ------------------------------------------- a stop, and a lost controller

// What still goes out once a session has ended: 8 ms and the command they end in.
constexpr double plannedMs = 12;

// Speed 0 brakes, and the client that drives goes meanwhile: the harder stop of
// the two counts, at once. It doesn't wait for the brake, the brake doesn't go
// on after it, and the next session starts as gently as any.
void test_lost_controller_ends_the_brake_of_speed_0() {
    for (double speed : {3.0, 10.0, 40.0, 100.0}) {
        char what[48];
        std::snprintf(what, sizeof what, "Speed %.0f", speed);
        double brakeMs = 0;
        for (bool lost : {false, true}) {
            ossm::begin();
            {
                ossm::Strokes strokes(160, speed);
                while (ossm::carriageMm() < 80) ossm::runMs(1);
                if (lost) ossm::endSessionIn(brakeMs / 2);
                const double ms = strokes.stop();
                if (!lost) {
                    brakeMs = ms;
                    continue;
                }
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(2, brakeMs / 2, ms, what);
                ossm::runMs(plannedMs);
                const double at = ossm::carriageMm();
                ossm::runMs(500);
                // At the lowest speeds the last step takes longer than that.
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, at, ossm::carriageMm(), what);
            }
            ossm::Strokes next(160, 10);
            // 100 mm/s, over 160 mm in thirds of 0.8 s.
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(10, msOfRamp(125), msForFiveMm(), what);
        }
    }
}

// The other way round: the client is gone, then the mode's loop comes to its
// Speed 0. There is nothing left for it to stop, nothing that it starts, and
// what the next mode has set by then stays.
void test_speed_0_after_a_lost_controller_moves_nothing() {
    MotionAxis &axis = ossm::begin();
    ossm::Strokes strokes(160, 40);
    while (ossm::carriageMm() < 80) ossm::runMs(1);
    ossm::endSessionIn(0);
    ossm::runMs(plannedMs);
    axis.setAcceleration(steps(70));
    const double at = ossm::carriageMm();
    TEST_ASSERT_EQUAL_DOUBLE(0, strokes.stop());
    strokes.start(40);
    ossm::runMs(500);
    TEST_ASSERT_EQUAL_DOUBLE(at, ossm::carriageMm());
    TEST_ASSERT_EQUAL_UINT32(steps(70), axis.getAcceleration());
}

// ------------------------------------------------------------- a smaller Depth

namespace {
// Plays on, with a remote that has the stroke applied again ten times a second
// or by knob, and gives how far out the carriage gets.
double mostWithin(double ms, ossm::Strokes &strokes, double speed, bool remote) {
    double most = ossm::carriageMm();
    for (int t = 0; t < ms; ++t) {
        if (remote && t % 100 == 99) strokes.remoteSpeed(speed);
        ossm::runMs(1);
        most = std::max(most, ossm::carriageMm());
    }
    return most;
}

// To this place on the way out.
void playTo(double mm) {
    while (ossm::carriageMm() < mm) ossm::runMs(1);
}
}  // namespace

// The running stroke goes no further than the new depth, or than a stop at the
// same moment would have let it. The next ones keep to the depth.
void test_smaller_depth_ends_the_stroke_on_its_way() {
    std::mt19937 random(20261224);
    const auto pick = [&](double from, double to) { return std::uniform_real_distribution<double>(from, to)(random); };
    for (int run = 0; run < 210; ++run) {
        const int pattern = run % ossm::patterns;
        const bool remote = pick(0, 1) < 0.5;
        const double speed = pick(0, 1) < 0.7 ? pick(10, 40) : pick(40, 100), depth = pick(5, 150);
        // The time of a stroke of 160 mm, and any moment of the first ones. Some
        // start at a smaller Depth, which is turned up before it is turned down.
        const double strokeMs = 1500 * 160 / (10 * speed), at = std::floor(pick(0.05, 2.5) * strokeMs);
        const double before = pick(0, 1) < 0.3 ? pick(60, 160) : 160;
        const auto share = static_cast<float>(pick(0, 1) < 0.3 ? pick(0.4, 1) : 1);
        double stands = 0;
        for (int stops = 1; stops >= 0; --stops) {
            ossm::begin();
            ossm::protect(share);
            ossm::Strokes strokes(160, speed, pattern);
            strokes.depth(before);
            mostWithin(at * 0.8, strokes, speed, remote);
            strokes.depth(160);
            mostWithin(at * 0.2, strokes, speed, remote);
            if (stops) {
                strokes.stop();
                stands = ossm::carriageMm();
                continue;
            }
            strokes.depth(depth);
            char what[96];
            std::snprintf(what, sizeof what, "%s, Speed %.1f%s, share %.1f, %.1f mm after %.0f ms",
                          ossm::patternName(pattern), speed, remote ? " by remote" : "", share, depth, at);
            // The engine sees it up to 2 ms later, the pulses up to 4 more.
            const double limit = std::max({depth, stands + 0.06 * speed + 0.2, ossm::carriageMm() + oneStep});
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(limit, mostWithin(strokeMs + 500, strokes, speed, remote), what);
            // Asked before it plays on: the compiler may take the arguments in any order.
            const double later = std::max(depth, ossm::carriageMm()) + oneStep;
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(later, mostWithin(strokeMs * 2, strokes, speed, remote), what);
        }
    }
}

// With room for it, the running stroke ends at the new depth and not before.
void test_stroke_ends_at_a_smaller_depth_when_it_can() {
    for (double speed : {5.0, 20.0, 60.0}) {
        // What a stop within 0.2 s needs, and a little for the few ms until then.
        const double need = 10 * speed * 0.13 + 1;
        for (double depth : {130.0, 90.0, 60.0}) {
            for (double room = need; room < depth - 5; room += 15) {
                ossm::begin();
                ossm::Strokes strokes(160, speed);
                playTo(depth - room);
                strokes.depth(depth);
                char what[64];
                std::snprintf(what, sizeof what, "Speed %.0f, %.0f mm before %.0f mm", speed, room, depth);
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, depth, mostWithin(500 + room / speed * 200, strokes, speed, false), what);
            }
        }
    }
}

// Near the over-voltage alarm the drive guard softens every brake: one that
// would just end at the depth is too soft then, and the hardest one ends it.
void test_smaller_depth_takes_the_drive_guards_share() {
    ossm::begin();
    ossm::protect(0.4f);
    ossm::Strokes strokes(160, 5);
    playTo(60);
    strokes.depth(70);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(71, mostWithin(3000, strokes, 5, false));
}

// Depth goes down bit by bit: every stroke still goes to the depth of its
// moment, and all the way back.
void test_depth_that_goes_down_slowly_leaves_the_strokes_whole() {
    for (double speed : {10.0, 40.0, 80.0}) {
        ossm::begin();
        ossm::Strokes strokes(160, speed);
        double depth = 160, last = 0;
        int strokesOut = 0;
        bool out = true;
        for (int t = 0; t < 12000; ++t) {
            if (t % 100 == 0 && depth > 60) strokes.depth(depth -= 1);
            ossm::runMs(1);
            const double mm = ossm::carriageMm();
            if (out ? mm < last : mm > last) {
                if (out) {
                    ++strokesOut;
                    TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(depth - oneStep, last);
                    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(depth + 3, last);
                } else {
                    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(oneStep, last);
                }
                out = !out;
            }
            last = mm;
        }
        TEST_ASSERT_GREATER_OR_EQUAL_INT(2, strokesOut);
    }
}

// The stroke that follows begins where the carriage stands, as gently as ever.
void test_stroke_after_a_shortened_one_is_the_patterns_own() {
    for (bool remote : {false, true}) {
        ossm::begin();
        ossm::Strokes strokes(160, 10);
        playTo(100);
        strokes.depth(60);
        double most = 0;
        for (int t = 1; ossm::carriageMm() >= most; ++t) {
            most = ossm::carriageMm();
            if (remote && t % 1000 == 0) strokes.remoteSpeed(10);
            ossm::runMs(0.1);
        }
        TEST_ASSERT_DOUBLE_WITHIN(2, 111, most);
        // Speed 10 is 100 mm/s: over 160 mm in thirds of 0.8 s.
        TEST_ASSERT_DOUBLE_WITHIN(15, msOfRamp(125), msForFiveMm());
        // ...and it goes all the way back.
        while (ossm::carriageMm() > 40) ossm::runMs(1);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(40 + oneStep, mostWithin(300, strokes, 10, remote));
        // What a remote changes on the way counts at once again.
        if (!remote) continue;
        while (ossm::carriageMm() > 5) ossm::runMs(1);
        playTo(20);
        strokes.depth(120);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 120, mostWithin(2000, strokes, 10, true));
    }
}

// Half'n'Half already turns round, softly, for another Stroke.
void test_smaller_depth_counts_for_a_stroke_that_turns_round() {
    ossm::begin();
    ossm::Strokes strokes(160, 5, 3);
    strokes.stroke(100);
    playTo(100);
    strokes.stroke(160);
    ossm::runMs(20);
    const double at = ossm::carriageMm();
    strokes.depth(95);
    // It goes 25 mm/s.
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(at + 3.2, mostWithin(3000, strokes, 5, false));
}

// A larger Depth counts from the next stroke, or at once with a remote.
void test_larger_depth_counts_as_before() {
    for (bool remote : {false, true}) {
        ossm::begin();
        ossm::Strokes strokes(160, 20);
        strokes.depth(80);
        ossm::runMs(3000);
        while (ossm::carriageMm() > 5) ossm::runMs(1);
        playTo(20);
        strokes.depth(120);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, remote ? 120 : 80, mostWithin(900, strokes, 20, remote));
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 120, mostWithin(3000, strokes, 20, remote));
    }
}

// Held at the motor's cap past the new depth, the carriage turns round at
// once, and what gives way later does not let it go past the new depth.
void test_smaller_depth_counts_for_a_held_stroke() {
    // The depth counts before the stroke meets anything...
    ossm::begin();
    ossm::Strokes shortened(160, 10);
    playTo(50);
    shortened.depth(110);
    shortened.body(90);
    playTo(91);
    ossm::runMs(100);
    shortened.body(1e9);
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(110 + oneStep, mostWithin(6000, shortened, 10, false));
    // ...or while it is held.
    for (double depth : {60.0, 120.0}) {
        ossm::begin();
        ossm::Strokes strokes(160, 10);
        strokes.body(90);
        playTo(91);
        ossm::runMs(200);
        const double pressing = ossm::carriageMm();
        TEST_ASSERT_GREATER_THAN_DOUBLE(90, pressing);
        strokes.depth(depth);
        if (depth < 90) {
            mostWithin(600, strokes, 10, false);
            TEST_ASSERT_LESS_THAN_DOUBLE(89, ossm::carriageMm());
        } else {
            strokes.body(1e9);
        }
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(std::max(depth, pressing) + oneStep, mostWithin(6000, strokes, 10, false));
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
    RUN_TEST(test_first_stroke_after_a_stop_is_as_soft_as_its_own_speed);
    RUN_TEST(test_move_that_only_gets_another_target_keeps_its_brake);
    RUN_TEST(test_lead_limit_does_not_bring_a_softer_brake);
    RUN_TEST(test_next_move_from_rest_is_softer);
    RUN_TEST(test_a_move_is_reported_as_slowed_when_the_ceiling_makes_it_longer);
    RUN_TEST(test_strokes_are_reported_while_the_ceiling_holds_them);
    RUN_TEST(test_force_limits_brake_is_never_softened);
    RUN_TEST(test_stop_is_short_at_every_speed);
    RUN_TEST(test_stop_takes_the_drive_guards_share);
    RUN_TEST(test_stroke_after_a_stop_starts_as_gently_as_the_ones_before);
    RUN_TEST(test_stop_holds_at_every_point_of_the_strokes);
    RUN_TEST(test_stop_holds_at_every_point_of_the_strokes_in_warm_up);
    RUN_TEST(test_strokes_after_a_stop_have_their_own_brake);
    RUN_TEST(test_stop_holds_while_the_carriage_stands_at_the_turn);
    RUN_TEST(test_lost_controller_ends_the_brake_of_speed_0);
    RUN_TEST(test_speed_0_after_a_lost_controller_moves_nothing);
    RUN_TEST(test_smaller_depth_ends_the_stroke_on_its_way);
    RUN_TEST(test_stroke_ends_at_a_smaller_depth_when_it_can);
    RUN_TEST(test_smaller_depth_takes_the_drive_guards_share);
    RUN_TEST(test_depth_that_goes_down_slowly_leaves_the_strokes_whole);
    RUN_TEST(test_stroke_after_a_shortened_one_is_the_patterns_own);
    RUN_TEST(test_smaller_depth_counts_for_a_stroke_that_turns_round);
    RUN_TEST(test_larger_depth_counts_as_before);
    RUN_TEST(test_smaller_depth_counts_for_a_held_stroke);
    RUN_TEST(test_lead_limit_has_no_work_outside_warm_up);
    RUN_TEST(test_lead_limit_slows_the_pulses_in_warm_up_and_ends_with_it);
    RUN_TEST(test_lead_record_stays_until_reset_and_a_new_session_learns_afresh);
    return UNITY_END();
}
