#include "ossm.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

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

// ------------------------------- the nearest and the deepest point in play

// The travel changes in the middle of a stroke, at any moment, in any pattern:
// one point, the other one, or the whole travel at once as when a remote sends
// the Depth that it knew before. Until the machine is in the new travel it
// stays between the old one and the new one, and it gets deeper by no more
// than 100 mm a second. A remote owns the speed in every other run.
void test_a_travel_that_changes_in_a_stroke_never_leaves_the_old_and_the_new_one() {
    using stroke_points::Span;
    std::mt19937 random(2896);
    const auto pick = [&](float from, float to) { return std::uniform_real_distribution<float>(from, to)(random); };
    const auto travel = [&] {
        const float nearest = pick(0, 170), deepest = nearest + pick(4, 188 - nearest);
        return Span{nearest, std::min(deepest, 188.0f)};
    };
    for (int pattern = 0; pattern < ossm::patterns; ++pattern) {
        double wider = 0;
        for (int run = 0; run < 60; ++run) {
            const Span old = travel();
            Span wanted = travel();
            if (run % 3 == 0) wanted.nearest = std::min(old.nearest, wanted.deepest - 4);
            if (run % 3 == 1) wanted = {std::min(wanted.nearest, old.deepest - 4), old.deepest};
            const float speed = pick(20, 100), sensation = pick(-100, 100);
            char what[160];
            std::snprintf(what, sizeof what, "%s, run %d: %.1f..%.1f mm to %.1f..%.1f mm, Speed %.0f, Sensation %.0f",
                          ossm::patternName(pattern), run, old.nearest, old.deepest, wanted.nearest, wanted.deepest,
                          speed, sensation);
            ossm::begin();
            ossm::Strokes strokes(pattern, sensation, old, speed);
            // It comes from the near end of the rail first, slowly if the travel is short.
            int at = 0;
            while (ossm::carriageMm() < old.nearest && ++at < 60000) ossm::runMs(1);
            const int arrived = at;
            at += 200 + static_cast<int>(pick(0, 2000));
            const double least = std::min(old.nearest, wanted.nearest) - oneStep;
            const double most = std::max(old.deepest, wanted.deepest) + oneStep;
            // Stop'n'Go may stand at the old end for 10 seconds first.
            const int settled = at + (pattern == 5 ? 12000 : 5000);
            for (int t = arrived; t < settled + 1000; ++t) {
                if (run % 2 && t % 100 == 50) strokes.remoteSpeed(speed);
                if (t >= at && t % 50 == 0) strokes.follow(wanted);
                ossm::runMs(1);
                const double mm = ossm::carriageMm();
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE((t < at ? old.deepest + oneStep : most), mm, what);
                TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE((t < at ? old.nearest - oneStep : least), mm, what);
                if (t < at) continue;
                // The first step of a change may be a whole 100 ms.
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(old.deepest + 10 + 0.1 * (t - at) + oneStep, mm, what);
                wider = std::max(wider, mm - old.deepest);
                if (t < settled) continue;
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(wanted.deepest + oneStep, mm, what);
                TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(wanted.nearest - oneStep, mm, what);
            }
        }
        // It did use the room it was given.
        TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(20, wider, ossm::patternName(pattern));
    }
}

namespace {
// How far the carriage gets on each way in, with a remote that repeats its
// speed ten times a second. With `points` the travel is set in play. Recorded
// for `playedMs` once the carriage is in its travel.
std::vector<double> waysIn(int pattern, float sensation, stroke_points::Span from, float speed, int playedMs,
                           const stroke_points::Span *points = nullptr, int startMs = 0) {
    ossm::begin();
    ossm::runMs(startMs);
    ossm::Strokes strokes(pattern, sensation, from, speed);
    int t = 0;
    const auto next = [&] {
        if (++t % 100 == 50) strokes.remoteSpeed(speed);
        ossm::runMs(1);
        return ossm::carriageMm();
    };
    while (next() < from.nearest && t < 60000) {}
    if (points != nullptr) {
        while (t < 60000 && (ossm::carriageMm() > points->deepest || t % 1000)) {
            if (t % 50 == 0) strokes.follow(*points);
            next();
        }
    }
    std::vector<double> ways;
    double last = ossm::carriageMm();
    bool in = false;
    for (const int until = t + playedMs; t < until;) {
        const double mm = next();
        if (in && mm < last) ways.push_back(last);
        if (mm != last) in = mm > last;
        last = mm;
    }
    return ways;
}

// Stroke Engine looks for the end of a stroke every 2 ms, and the pulses are
// filled up every 4 ms. How the two fall together is decided by the moment of
// the start and makes 8 % in 10 mm at Speed 100: the faster one counts.
double strokesASecond(int pattern, float sensation, stroke_points::Span from, float speed,
                      const stroke_points::Span *points = nullptr) {
    constexpr int playedMs = 6000;
    size_t most = 0;
    for (int startMs : {0, 1})
        most = std::max(most, waysIn(pattern, sensation, from, speed, playedMs, points, startMs).size());
    return most / (playedMs / 1000.0);
}
}  // namespace

// A person who wants less turns the deepest point down, up to the nearest one.
// The machine must not stroke more often then than today in the same travel,
// where Depth is turned down and the usual Stroke stays set. Half'n'Half and
// Deeper leave strokes out there, because their shorter ones find no room: now
// that they have it, they may stroke as often as Simple Stroke.
void test_a_short_travel_strokes_no_more_often_than_with_depth_turned_down() {
    constexpr float usualMm = 0.01f * stroke_points::usualStroke * ossm::railMm, nearest = 90;
    constexpr int halfnHalf = 3, deeper = 4, insist = 6;
    for (float speed : {10.0f, 40.0f, 100.0f}) {
        for (float mm : {4.0f, 10.0f, 30.0f, 70.0f}) {
            const stroke_points::Span today{mm - usualMm, mm}, points{nearest, nearest + mm};
            const double simple = strokesASecond(0, 0, today, speed);
            for (int pattern = 0; pattern < ossm::patterns; ++pattern) {
                for (float sensation : {-95.0f, 0.0f, 40.0f, 90.0f}) {
                    // Insist below 0 stays at the near end of the stroke, which Depth has taken off the rail.
                    const float mirrored = pattern == insist ? std::fabs(sensation) : sensation;
                    const double own = strokesASecond(pattern, mirrored, today, speed);
                    const double now = strokesASecond(pattern, sensation, {nearest, 188}, speed, &points);
                    char what[160];
                    std::snprintf(what, sizeof what,
                                  "%s, %.0f mm, Speed %.0f, Sensation %.0f: today %.2f, Simple Stroke %.2f, now %.2f",
                                  ossm::patternName(pattern), mm, speed, sensation, own, simple, now);
                    // Their shorter strokes in 4 mm are only a few pulses long and end a pulse early.
                    const double slack = mm < 5 && (pattern == halfnHalf || pattern == deeper) ? 1.12 : 1.02;
                    if (std::getenv("SHOW") != nullptr) std::puts(what);
                    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(std::max(own, simple) * slack + 0.17, now, what);
                }
            }
        }
    }
}

// Half'n'Half takes turns: a half stroke, a full one. A remote that repeats its
// speed on the way out must not swap them.
void test_half_and_full_strokes_take_turns_with_a_remote() {
    const std::vector<double> ways = waysIn(3, 0, {50, 150}, 30, 10000);
    TEST_ASSERT_GREATER_THAN(8, ways.size());
    for (size_t i = 1; i < ways.size(); ++i) TEST_ASSERT_DOUBLE_WITHIN(1, 250, ways[i - 1] + ways[i]);
}

// The same in Streaming, with the points of a script: 0 is the deepest and
// 100 the nearest one.
void test_a_travel_that_changes_in_a_stream_never_leaves_the_old_and_the_new_one() {
    using stroke_points::StreamTravel;
    using stroke_points::Travel;
    constexpr float railSteps = ossm::railMm * ossm::stepsPerMm;
    std::mt19937 random(2896);
    const auto pick = [&](float from, float to) { return std::uniform_real_distribution<float>(from, to)(random); };
    for (int run = 0; run < 400; ++run) {
        const Travel old{pick(5, 100), pick(5, 100)}, wanted{pick(5, 100), pick(5, 100)};
        const auto ends = [&](Travel travel) {
            const double deepest = 0.01 * travel.depth * ossm::railMm;
            return std::pair<double, double>(deepest * (1 - 0.01 * travel.stroke), deepest);
        };
        const auto [oldNearest, oldDeepest] = ends(old);
        const auto [newNearest, newDeepest] = ends(wanted);
        constexpr double slack = 3 * oneStep;  // both ends are cut to whole steps
        const int at = 3000 + static_cast<int>(pick(0, 1000));
        char what[128];
        std::snprintf(what, sizeof what, "run %d: %.1f..%.1f mm to %.1f..%.1f mm", run, oldNearest, oldDeepest,
                      newNearest, newDeepest);
        ossm::begin();
        StreamTravel travel;
        for (int t = 0, next = 0; t < at + 5000; ++t) {
            travel.pass(t < at ? old : wanted, t >= at, railSteps, ossm::stepsPerMm, static_cast<uint32_t>(t));
            if (t >= next) {
                const int timeMs = static_cast<int>(pick(80, 600));
                next = t + timeMs;
                const int32_t target = -streaming_logic::scaleStreamPosition(static_cast<int>(pick(0, 101)),
                                                                             travel.length(), travel.nearest());
                ossm::streamTo(target / ossm::stepsPerMm, timeMs);
            }
            ossm::runMs(1);
            const double mm = ossm::carriageMm();
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE((t < at ? oldDeepest : std::max(oldDeepest, newDeepest)) + slack,
                                                     mm, what);
            if (t < 2000) continue;
            TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(
                (t < at ? oldNearest : std::min(oldNearest, newNearest)) - slack, mm, what);
            if (t < at) continue;
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(oldDeepest + 0.1 * (t - at + 1) + slack, mm, what);
            if (t < at + 4000) continue;
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(newDeepest + slack, mm, what);
            TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(newNearest - slack, mm, what);
        }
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

// The drive guard and Warm Up's lead limit change the ramp in the middle of a
// stroke, and a mode puts the settings of its next stroke while one runs. The
// brake then has to be the one the stroke has by now, not the one it began with.
void test_a_stroke_ended_early_never_passes_its_end_whatever_changed_its_ramp() {
    constexpr double end = 150;
    for (const char *next : {"the same", "harder", "softer", "both, harder first"}) {
        for (int limit = 0; limit < 3; ++limit) {
            for (double at = 20; at < end; at += 5) {
                MotionAxis &axis = ossm::begin();
                axis.setSpeedInHz(steps(300));
                axis.setAcceleration(steps(9000));
                axis.moveTo(steps(end));
                while (ossm::carriageMm() < 10) ossm::runMs(1);
                if (*next == 'h' || *next == 'b') {
                    axis.setSpeedInHz(steps(600));
                    axis.setAcceleration(steps(36000));
                }
                if (*next == 's') {
                    axis.setSpeedInHz(steps(100));
                    axis.setAcceleration(steps(1000));
                }
                if (limit == 1) ossm::leadLimit(200);
                if (limit == 2) ossm::protect(0.4f, 200);
                double furthest = 0;
                const auto look = [&] {
                    ossm::runMs(1);
                    furthest = std::max(furthest, ossm::carriageMm());
                };
                while (ossm::carriageMm() < at) look();
                if (limit == 1) ossm::leadLimit(0);
                if (*next == 'b') {
                    axis.setSpeedInHz(steps(100));
                    axis.setAcceleration(steps(1000));
                }
                for (int ms = 0; ms < 8; ++ms) look();
                force_limit::endStroke(axis, steps(50000), 0, nullptr, [&] { look(); return true; });
                char what[80];
                std::snprintf(what, sizeof what, "next stroke %s, limit %d, ended at %.0f mm", next, limit, at);
                if (std::getenv("SHOW") != nullptr) std::printf("%s: %.2f\n", what, furthest);
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(end + oneStep, furthest, what);
            }
        }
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
    RUN_TEST(test_a_travel_that_changes_in_a_stroke_never_leaves_the_old_and_the_new_one);
    RUN_TEST(test_a_short_travel_strokes_no_more_often_than_with_depth_turned_down);
    RUN_TEST(test_half_and_full_strokes_take_turns_with_a_remote);
    RUN_TEST(test_a_travel_that_changes_in_a_stream_never_leaves_the_old_and_the_new_one);
    RUN_TEST(test_move_that_only_gets_another_target_keeps_its_brake);
    RUN_TEST(test_lead_limit_does_not_bring_a_softer_brake);
    RUN_TEST(test_next_move_from_rest_is_softer);
    RUN_TEST(test_a_move_is_reported_as_slowed_when_the_ceiling_makes_it_longer);
    RUN_TEST(test_strokes_are_reported_while_the_ceiling_holds_them);
    RUN_TEST(test_force_limits_brake_is_never_softened);
    RUN_TEST(test_a_stroke_ended_early_never_passes_its_end_whatever_changed_its_ramp);
    RUN_TEST(test_lead_limit_has_no_work_outside_warm_up);
    RUN_TEST(test_lead_limit_slows_the_pulses_in_warm_up_and_ends_with_it);
    RUN_TEST(test_lead_record_stays_until_reset_and_a_new_session_learns_afresh);
    return UNITY_END();
}
