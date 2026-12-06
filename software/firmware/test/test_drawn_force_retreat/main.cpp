#include <unity.h>
#include <algorithm>
#include <cmath>
#include <vector>

#include "drawn_force_retreat.h"

using namespace drawn_pattern;

namespace {
// One stroke a cycle: shallow at phase 0, deep half way.
const char smooth[] = "000a254f7fb0daf5fff5dab07f4f250a";
// Two pushes a cycle: a shallow one, a short rest part way back, then a deep one.
const char twoPushes[] = "0010305060605040404060a0d0f0d0a060402010";
constexpr int32_t lower = -2000, upper = -1000;  // 1000 steps, 50 mm at 20 steps/mm
constexpr double span = upper - lower;
constexpr double row = .002, margin = 20;          // 2 ms rows, 1 mm
constexpr double acceleration = 500000;           // the drawn budget, steps/s²

Waveform decode(const char *hex, size_t length, uint32_t periodMs = 2000) {
    Waveform curve;
    TEST_ASSERT_TRUE(curve.decode(hex, length, periodMs));
    return curve;
}

double extendingPhase(const Waveform &curve) {
    // Half way into the first push: extending fast.
    double best = 0, steepest = 0;
    for (double p = 0; p < .5; p += .001) {
        const double slope = curve.phaseDerivative(p, 1);
        if (slope > steepest) { steepest = slope; best = p; }
    }
    return best;
}

RetreatPlan plan(const Waveform &curve, double phase, double rate) {
    return planRetreat(curve, phase, rate, rate, 0, lower, upper, acceleration, row, margin);
}

// Rows of the carriage's base position while it is away, at a steady rate.
struct Run {
    std::vector<double> base;
    std::vector<uint32_t> stage;
    double phase = 0;  // unwrapped
};
Run follow(const Waveform &curve, Retreat r, double phase, double rate, double dt = row) {
    const auto need = [&](double distance) {
        return minimumReturnPhase(distance, curve.maximumSlope(span), curve.maximumCurvature(span),
                                  curve.maximumThird(span));
    };
    Run out;
    out.phase = phase;
    for (unsigned i = 0; i < 100000 && r.active(); ++i) {
        r.advance(dt, rate * dt, need);
        out.phase += rate * dt;
        out.base.push_back(r.base());
        out.stage.push_back(r.stage);
    }
    return out;
}
}  // namespace

void setUp() {}
void tearDown() {}

// Per unit of phase, the return over minimumReturnPhase is no steeper, no
// more curved and no jerkier than the drawing at its steepest: whatever
// keeps the drawing inside the machine's limits keeps the return inside
// them too.
void test_a_return_is_never_steeper_curved_or_jerkier_than_the_drawing() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    const double slope = curve.maximumSlope(span), curvature = curve.maximumCurvature(span),
                 third = curve.maximumThird(span);
    for (double distance : {1., 20., 250., 700., 1000.}) {
        const double phase = minimumReturnPhase(distance, slope, curvature, third);
        TEST_ASSERT_TRUE(phase > 0 && phase < 2);
        const unsigned n = 20000;
        const double h = phase / n;
        std::vector<double> x(n + 1);
        for (unsigned i = 0; i <= n; ++i) x[i] = distance * ReturnShape::position(double(i) / n);
        double d1 = 0, d2 = 0, d3 = 0;
        for (unsigned i = 0; i + 3 <= n; ++i) {
            d1 = std::max(d1, std::abs(x[i + 1] - x[i]) / h);
            d2 = std::max(d2, std::abs(x[i + 2] - 2 * x[i + 1] + x[i]) / (h * h));
            d3 = std::max(d3, std::abs(x[i + 3] - 3 * x[i + 2] + 3 * x[i + 1] - x[i]) / (h * h * h));
        }
        TEST_ASSERT_TRUE(d1 <= slope * 1.001);
        TEST_ASSERT_TRUE(d2 <= curvature * 1.001);
        TEST_ASSERT_TRUE(d3 <= third * 1.01);
        // And at least one of the three is used fully: not slower than needed.
        TEST_ASSERT_TRUE(d1 > slope * .99 || d2 > curvature * .99 || d3 > third * .97);
    }
    TEST_ASSERT_EQUAL_DOUBLE(0, minimumReturnPhase(0, slope, curvature, third));
    TEST_ASSERT_TRUE(std::isinf(minimumReturnPhase(5, 0, curvature, third)));
}

// The brake is 40 ms (whole rows) unless the acceleration budget needs
// longer, it starts on the drawing's own path and speed, and the rest point
// is a stationary knot at least a millimetre shallower than the stop, far
// enough ahead for the return.
void test_plan_brakes_on_whole_rows_and_returns_to_a_shallower_rest_point() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    const double phase = extendingPhase(curve);
    for (double rate : {.25, .5, 1., 2.}) {
        const auto result = plan(curve, phase, rate);
        TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(result.outcome));
        const auto &r = result.retreat;
        TEST_ASSERT_EQUAL_UINT32(Retreat::Braking, r.stage);
        const double speed = span * curve.phaseDerivative(phase, 1) * rate;
        const double rows = r.brakeLeft / row;
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(rows), rows);
        TEST_ASSERT_TRUE(r.brakeLeft >= retreatBrakeSeconds - 1e-12);
        TEST_ASSERT_TRUE(r.deceleration <= acceleration * (1 + 1e-12));
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, speed, r.deceleration * r.brakeLeft);
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, upper - span * curve.position(phase), r.position);
        const double stop = r.position - .5 * r.deceleration * r.brakeLeft * r.brakeLeft;
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, upper - span * result.stopHeight, stop);
        // Shallower than the stop by at least the margin, or the shallowest point.
        TEST_ASSERT_TRUE(r.to >= stop + margin - 1e-6 ||
                         std::abs(r.to - (upper - span * curve.minimumHeight())) < 1e-6);
        // phaseLeft lands on a knot at that depth with zero slope.
        const double at = phase + r.phaseLeft;
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, r.to, upper - span * curve.position(at));
        TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0, curve.phaseDerivative(at, 1));
        const double need = minimumReturnPhase(std::abs(r.to - stop), curve.maximumSlope(span),
                                               curve.maximumCurvature(span), curve.maximumThird(span));
        TEST_ASSERT_TRUE(r.phaseLeft >= need + rate * r.brakeLeft - 1e-12);
    }
}

// A drawing that is retracting has no push to end, and one that stops
// extending shallower than a brake would stop turns back on its own.
void test_a_retracting_or_turning_drawing_is_left_alone() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::NotExtending), int(plan(curve, .75, 1).outcome));
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::NotExtending), int(plan(curve, .3, 0).outcome));
    // Just short of the deepest point the drawing is still extending, but
    // slowly enough that it turns within the brake's distance.
    double turning = -1;
    for (double p = .30; p < .5; p += .0005) {
        if (curve.phaseDerivative(p, 1) <= 0) break;
        if (plan(curve, p, 2).outcome == RetreatPlan::Outcome::DrawingTurnsFirst) { turning = p; break; }
    }
    TEST_ASSERT_TRUE(turning > 0);
    TEST_ASSERT_TRUE(curve.phaseDerivative(turning, 1) > 0);
    // No usable limits: playback ends as before rather than guess.
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Unplanned),
                          int(planRetreat(curve, .2, 1, 1, 0, lower, upper, 0, row, margin).outcome));
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Unplanned),
                          int(planRetreat(curve, .2, 1, 1, 0, upper, lower, acceleration, row, margin).outcome));
}

// The rest point is the first stationary knot ahead that is at least the
// margin shallower than the stop (or the drawing's shallowest point) and
// far enough ahead for the brake and the return. Checked against a brute
// force search at every phase and several clock rates.
void test_rest_point_is_the_first_usable_rest_ahead() {
    const auto curve = decode(twoPushes, sizeof(twoPushes) - 1);
    const double slope = curve.maximumSlope(span), curvature = curve.maximumCurvature(span),
                 third = curve.maximumThird(span);
    unsigned planned = 0, toShallowest = 0, partWay = 0;
    for (double rate : {.25, .5, 1., 2.}) {
        for (double phase = 0; phase < 1; phase += .0025) {
            const auto result = plan(curve, phase, rate);
            if (result.outcome != RetreatPlan::Outcome::Planned) continue;
            ++planned;
            const auto &r = result.retreat;
            const double brakePhase = rate * r.brakeLeft;
            const auto usable = [&](double distance, double height, bool stationary) {
                const double need = minimumReturnPhase(span * (result.stopHeight - height), slope, curvature, third);
                return stationary && distance >= brakePhase + need &&
                       (height <= result.stopHeight - margin / span || height <= curve.minimumHeight());
            };
            double first = -1, firstHeight = 0;
            curve.visitKnots(phase, curve.knotCount() * 4, [&](double distance, double height, auto stationary) {
                if (!usable(distance, height, stationary())) return false;
                first = distance;
                firstHeight = height;
                return true;
            });
            TEST_ASSERT_DOUBLE_WITHIN(1e-12, first, r.phaseLeft);
            TEST_ASSERT_DOUBLE_WITHIN(1e-12, firstHeight, result.restHeight);
            TEST_ASSERT_TRUE(result.restHeight < result.stopHeight);
            if (result.restHeight == curve.minimumHeight()) ++toShallowest;
            else ++partWay;
        }
    }
    TEST_ASSERT_GREATER_THAN_UINT(100, planned);
    TEST_ASSERT_GREATER_THAN_UINT(0, toShallowest);
    TEST_ASSERT_GREATER_THAN_UINT(0, partWay);
    // A shallow push cut early goes back to the start: the 0x40 rest part
    // way back is deeper than where it stopped.
    const auto low = plan(curve, .06, .5);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(low.outcome));
    TEST_ASSERT_EQUAL_DOUBLE(curve.minimumHeight(), low.restHeight);
    // Cut near the top of the shallow push, the carriage rejoins at the
    // 0x40 rest within the same cycle.
    const auto high = plan(curve, .16, .5);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(high.outcome));
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0x40 / 255., high.restHeight);
    TEST_ASSERT_TRUE(high.retreat.phaseLeft < 1);
}

// Brake, return, rejoin: the carriage never goes deeper than the stop, the
// brake ends at rest on a row boundary, the return is monotone back to the
// rest point, and the carriage is handed back exactly when the drawing
// reaches it, on the drawing's own clock.
void test_retreat_brakes_returns_and_rejoins_on_the_drawings_clock() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    const double phase = extendingPhase(curve), rate = 1;
    const auto result = plan(curve, phase, rate);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(result.outcome));
    const auto &r = result.retreat;
    const auto run = follow(curve, r, phase, rate);
    const unsigned brakeRows = static_cast<unsigned>(std::lround(r.brakeLeft / row));
    TEST_ASSERT_TRUE(run.base.size() > brakeRows + 10);
    for (unsigned i = 0; i + 1 < brakeRows; ++i) TEST_ASSERT_EQUAL_UINT32(Retreat::Braking, run.stage[i]);
    TEST_ASSERT_EQUAL_UINT32(Retreat::Returning, run.stage[brakeRows - 1]);
    TEST_ASSERT_EQUAL_UINT32(Retreat::None, run.stage.back());
    const double stop = upper - span * result.stopHeight;
    double previous = r.position, step = r.position - run.base[0];
    for (unsigned i = 0; i < brakeRows; ++i) {
        const double moved = previous - run.base[i];  // deeper is negative counts
        TEST_ASSERT_TRUE(moved >= -1e-9);
        TEST_ASSERT_TRUE(moved <= step + 1e-9);         // slowing every row
        step = moved;
        previous = run.base[i];
    }
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, stop, run.base[brakeRows - 1]);
    for (unsigned i = brakeRows; i + 1 < run.base.size(); ++i) {
        TEST_ASSERT_TRUE(run.base[i] >= stop - 1e-9);    // never deeper than the stop
        TEST_ASSERT_TRUE(run.base[i] >= run.base[i - 1] - 1e-9);  // only back
    }
    // Handed back at the rest point, when the drawing is there.
    const double last = run.base[run.base.size() - 2];
    TEST_ASSERT_DOUBLE_WITHIN(.5, r.to, last);
    TEST_ASSERT_DOUBLE_WITHIN(rate * row + 1e-9, phase + r.phaseLeft, run.phase);
    TEST_ASSERT_DOUBLE_WITHIN(.5, r.to, upper - span * curve.position(run.phase));
}

// The return runs on the drawing's phase: a pause (no phase) holds it, a
// slower clock stretches it, and it still arrives with the drawing.
void test_return_holds_with_the_drawing_and_follows_its_clock() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    const double phase = extendingPhase(curve);
    auto r = plan(curve, phase, 1).retreat;
    const auto need = [&](double distance) {
        return minimumReturnPhase(distance, curve.maximumSlope(span), curve.maximumCurvature(span),
                                  curve.maximumThird(span));
    };
    while (r.stage == Retreat::Braking) r.advance(row, row, need);
    for (unsigned i = 0; i < 50; ++i) r.advance(row, row, need);
    const double held = r.base();
    for (unsigned i = 0; i < 500; ++i) r.advance(row, 0, need);  // Speed zero or an authored hold
    TEST_ASSERT_EQUAL_DOUBLE(held, r.base());
    TEST_ASSERT_EQUAL_UINT32(Retreat::Returning, r.stage);
    double covered = 0;
    while (r.active()) {
        r.advance(row, row * .3, need);
        covered += row * .3;
    }
    TEST_ASSERT_TRUE(covered > 0);
}

// If the drawing reached the rest point's neighbourhood during the brake
// (Speed raised), the same point is taken a whole cycle later, so the
// return is never rushed and still meets the drawing there.
void test_a_rest_point_that_came_too_close_is_taken_a_cycle_later() {
    const auto curve = decode(smooth, sizeof(smooth) - 1);
    const double slope = curve.maximumSlope(span), curvature = curve.maximumCurvature(span),
                 third = curve.maximumThird(span);
    const auto need = [&](double distance) { return minimumReturnPhase(distance, slope, curvature, third); };
    Retreat r;
    r.stage = Retreat::Braking;
    r.position = -1700;
    r.deceleration = 250000;
    r.brakeLeft = .04;
    r.to = -1000;
    r.phaseLeft = .05;  // planned for a slow clock
    for (unsigned i = 0; i < 20; ++i) r.advance(row, .01, need);  // the clock ran 5x faster
    TEST_ASSERT_EQUAL_UINT32(Retreat::Returning, r.stage);
    const double stop = -1700 - .5 * 250000 * .04 * .04;
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, stop, r.position);
    const double minimum = need(std::abs(r.to - r.position));
    TEST_ASSERT_TRUE(r.phaseLeft >= minimum);
    // A whole number of cycles was added to what was left (-0.15).
    const double cycles = r.phaseLeft + .15;
    TEST_ASSERT_DOUBLE_WITHIN(1e-9, std::round(cycles), cycles);
    TEST_ASSERT_EQUAL_DOUBLE(r.phaseLeft, r.phaseSpan);
}

// A shorter step inside a row never ends the brake, and phase that rounds
// a hold point is not mistaken for a lap.
void test_brake_ends_only_on_its_last_whole_row_and_phase_never_laps_backward() {
    Retreat r;
    r.stage = Retreat::Braking;
    r.deceleration = 100000;
    r.brakeLeft = .004;
    r.to = 0;
    r.phaseLeft = 1;
    const auto need = [](double) { return 0.; };
    auto partial = r;
    partial.advance(.002, 0, need);
    TEST_ASSERT_EQUAL_UINT32(Retreat::Braking, partial.stage);
    auto probe = partial;
    probe.advance(.002 * 2047 / 2048, 0, need);
    TEST_ASSERT_EQUAL_UINT32(Retreat::Braking, probe.stage);
    partial.advance(.002, 0, need);
    TEST_ASSERT_EQUAL_UINT32(Retreat::Returning, partial.stage);
    TEST_ASSERT_EQUAL_DOUBLE(0, partial.brakeLeft);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, -.5 * 100000 * .004 * .004, partial.position);

    TEST_ASSERT_DOUBLE_WITHIN(1e-12, .02, phaseTravel(.99, .01));
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, .01, phaseTravel(.5, .51));
    TEST_ASSERT_EQUAL_DOUBLE(0, phaseTravel(.5, .5 - 1e-12));
    TEST_ASSERT_EQUAL_DOUBLE(0, phaseTravel(.5, .5));
}

// Knots are visited in playback order from the drawing's start, with the
// phase still to go and their depth, and stationary exactly where the
// drawing turns or rests.
void test_knots_are_visited_in_playback_order_with_their_turns() {
    const auto curve = decode(twoPushes, sizeof(twoPushes) - 1);
    TEST_ASSERT_EQUAL_UINT(20, curve.knotCount());
    TEST_ASSERT_EQUAL_DOUBLE(0, curve.minimumHeight());
    std::vector<double> ahead, heights;
    std::vector<bool> turns;
    curve.visitKnots(.01, 25, [&](double distance, double height, auto stationary) {
        ahead.push_back(distance);
        heights.push_back(height);
        turns.push_back(stationary());
        return false;
    });
    TEST_ASSERT_EQUAL_UINT(25, ahead.size());
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, .05 - .01, ahead[0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 1 - .01, ahead[19]);  // the start again, one cycle on
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, 0x10 / 255., heights[0]);
    TEST_ASSERT_EQUAL_DOUBLE(0, heights[19]);
    // 0x60 0x60 (knots 4-5) and the 0x40 rest (6-8) turn or rest; the deep
    // top (knot 13) turns; the bottom (knot 0 = index 19) turns.
    TEST_ASSERT_TRUE(turns[3] && turns[4]);
    TEST_ASSERT_TRUE(turns[6] && turns[7]);
    TEST_ASSERT_TRUE(turns[12]);
    TEST_ASSERT_TRUE(turns[19]);
    TEST_ASSERT_FALSE(turns[0] || turns[1] || turns[10]);
    for (size_t i = 0; i < turns.size(); ++i)
        if (turns[i]) TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0, curve.phaseDerivative(.01 + ahead[i], 1));
}

// An effect pushing over a drawing at rest (a hold, or the clock paused):
// the push is the effect's, so the carriage goes back from where it is with
// no brake. Without an effect a resting drawing has nothing to end.
void test_an_effect_over_a_resting_drawing_goes_back_without_a_brake() {
    const auto curve = decode(twoPushes, sizeof(twoPushes) - 1);
    const double rest = .4;  // the 0x40 hold, knots 7 to 9
    TEST_ASSERT_EQUAL_DOUBLE(0, curve.phaseDerivative(rest, 1));
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::NotExtending), int(plan(curve, rest, 1).outcome));
    const auto result = planRetreat(curve, rest, 1, 1, 0, lower, upper, acceleration, row, margin, true);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(result.outcome));
    TEST_ASSERT_EQUAL_DOUBLE(0, result.retreat.brakeLeft);
    TEST_ASSERT_EQUAL_DOUBLE(0, result.retreat.deceleration);
    TEST_ASSERT_DOUBLE_WITHIN(1e-12, curve.position(rest), result.stopHeight);
    TEST_ASSERT_EQUAL_DOUBLE(curve.minimumHeight(), result.restHeight);
    // A clock stopped mid-push (an authored pause) counts as at rest too.
    const auto paused = planRetreat(curve, .6, 0, 1, 0, lower, upper, acceleration, row, margin, true);
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::Planned), int(paused.outcome));
    TEST_ASSERT_EQUAL_DOUBLE(0, paused.retreat.brakeLeft);
    // Straight into the return, never deeper than where it was.
    const auto run = follow(curve, result.retreat, rest, 1);
    TEST_ASSERT_EQUAL_UINT32(Retreat::Returning, run.stage[0]);
    for (size_t i = 0; i + 1 < run.base.size(); ++i) {
        TEST_ASSERT_TRUE(run.base[i] >= result.retreat.position - 1e-9);
        if (i) TEST_ASSERT_TRUE(run.base[i] >= run.base[i - 1] - 1e-9);
    }
    // An effect over a drawing that is already retracting is left alone.
    TEST_ASSERT_EQUAL_INT(int(RetreatPlan::Outcome::NotExtending),
                          int(planRetreat(curve, .8, 1, 1, 0, lower, upper, acceleration, row, margin, true).outcome));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_return_is_never_steeper_curved_or_jerkier_than_the_drawing);
    RUN_TEST(test_plan_brakes_on_whole_rows_and_returns_to_a_shallower_rest_point);
    RUN_TEST(test_a_retracting_or_turning_drawing_is_left_alone);
    RUN_TEST(test_rest_point_is_the_first_usable_rest_ahead);
    RUN_TEST(test_retreat_brakes_returns_and_rejoins_on_the_drawings_clock);
    RUN_TEST(test_return_holds_with_the_drawing_and_follows_its_clock);
    RUN_TEST(test_a_rest_point_that_came_too_close_is_taken_a_cycle_later);
    RUN_TEST(test_brake_ends_only_on_its_last_whole_row_and_phase_never_laps_backward);
    RUN_TEST(test_knots_are_visited_in_playback_order_with_their_turns);
    RUN_TEST(test_an_effect_over_a_resting_drawing_goes_back_without_a_brake);
    return UNITY_END();
}
