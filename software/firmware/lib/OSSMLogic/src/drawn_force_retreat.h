#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "drawn_waveform.h"

// Force Limit inside a drawn or saved pattern (docs/ossm-hat.md, "Force
// Limit and Warm Up Mode"). Pure logic, no hardware.
//
// A drawing is a timed path with no stroke to end, so retracting early is a
// re-plan inside the drawing. The drawing's clock never stops; only the
// carriage leaves its path for a while:
//
//   1. Brake. The push that reached the limit ends with a constant
//      deceleration, like the other modes' 40 ms brake: 40 ms, or longer
//      only if the drawing's acceleration budget needs it, rounded up to
//      whole rows.
//   2. Go back. From where it stopped, the carriage moves back to the
//      drawing's next rest point (a knot where the drawing has zero slope)
//      that is at least a millimetre shallower than the stop, or failing
//      that to the drawing's shallowest point. The move (ReturnShape) leaves
//      and arrives at rest, and it runs on the drawing's own clock: it
//      arrives exactly when the drawing reaches that point.
//   3. Rejoin. From that point on the carriage follows the drawing again,
//      at the drawing's own time.
//
// The return is never steeper, more curved or jerkier per unit of phase
// than the drawing itself (minimumReturnPhase), so the pace that keeps the
// drawing within the machine's speed, acceleration and jerk keeps the
// return within them too, at any Speed and through live edits. A pause to
// zero, Stop or an authored hold stops the drawing's clock and with it the
// return. Vibration effects fade out while the carriage is away and fade
// back in after the rejoin; a limit reached while only an effect moves the
// carriage over a resting drawing goes back from where it is, with no brake.
namespace drawn_pattern {

// The way back, s(u) = 3u^2 - 2u^3 for u in [0, 1]: no speed at either end.
// It leaves with an acceleration toward the shallow end, the direction the
// brake was already pushing, so the carriage turns straight round instead
// of resting at the limit, and it arrives decelerating, as the drawing does
// into a low point. Maxima of |s'|, |s''| and |s'''| on [0, 1].
struct ReturnShape {
    static constexpr double slope = 1.5, curvature = 6, third = 12;
    static double position(double u) {
        if (u <= 0) return 0;
        if (u >= 1) return 1;
        return u * u * (3 - 2 * u);
    }
};

// The carriage's own path while it is away from the drawing. Part of the
// planner's cursor (frame_plan::Cursor), so every field is a plain word.
struct Retreat {
    enum Stage : uint32_t { None = 0, Braking = 1, Returning = 2 };
    uint32_t stage = None;
    uint32_t unused = 0;
    // Native steps (extension counts down). Braking: the base position now.
    // Returning: where the return began, at rest.
    double position = 0;
    // Braking: the constant deceleration (steps/s²) and the time still to
    // go. The carriage is at rest when brakeLeft reaches zero.
    double deceleration = 0, brakeLeft = 0;
    // The drawing's rest point the carriage returns to (native steps).
    double to = 0;
    // Drawing phase still to go until the drawing reaches `to`, counted
    // from the yield, and (Returning) what it was when the return began.
    double phaseLeft = 0, phaseSpan = 0;

    bool active() const { return stage != None; }

    // The carriage's base position, without vibration.
    double base() const {
        if (stage != Returning || !(phaseSpan > 0)) return position;
        const double u = std::min(1., std::max(0., 1 - phaseLeft / phaseSpan));
        return position + (to - position) * ReturnShape::position(u);
    }

    // Advance by `seconds` of time and `phase` of drawing phase covered in
    // that time. `need(distance)` is the least phase a return of that many
    // steps may take (minimumReturnPhase). The brake ends only at a whole
    // row, so a shorter step never leaves it.
    template <class Need>
    void advance(double seconds, double phase, Need need) {
        phaseLeft -= phase;
        if (stage == Braking) {
            const bool last = brakeLeft <= seconds * (1 + 1e-9) + 1e-15;
            const double t = last ? brakeLeft : seconds;
            // v(t) = -deceleration * (brakeLeft - t): extending, slowing.
            position -= deceleration * (brakeLeft * t - .5 * t * t);
            brakeLeft = last ? 0 : brakeLeft - t;
            if (!last) return;
            stage = Returning;
            // The point was chosen for the Speed at the yield. If the
            // drawing has meanwhile come too close to it (or passed it),
            // take the same point one or more cycles later.
            double minimum = need(std::abs(to - position));
            if (!std::isfinite(minimum)) minimum = 0;  // a flat drawing never yields
            if (phaseLeft < minimum) phaseLeft += std::ceil(minimum - phaseLeft);
            phaseSpan = phaseLeft;
            return;
        }
        if (stage == Returning && phaseLeft <= 0) stage = None;
    }
};

// Drawing phase covered between two cursor phases (each in [0, 1)). Phase
// never runs backward; rounding at an authored hold is not a lap.
inline double phaseTravel(double from, double to) {
    double travel = to - from;
    if (travel < -.5) travel += 1;
    return travel > 0 ? travel : 0;
}

// Least drawing phase over which the return may cover `distance` steps:
// the return's per-phase slope, curvature and third derivative,
// distance * s^(k)(u) / phase^k, stay at or below the drawing's own
// maxima (Waveform::maximumSlope/Curvature/Third for the same span).
inline double minimumReturnPhase(double distance, double slope, double curvature, double third) {
    distance = std::abs(distance);
    if (!(distance > 0)) return 0;
    if (!(slope > 0 && curvature > 0 && third > 0)) return HUGE_VAL;
    return std::max({ReturnShape::slope * distance / slope, std::sqrt(ReturnShape::curvature * distance / curvature),
                     std::cbrt(ReturnShape::third * distance / third)});
}

constexpr double retreatBrakeSeconds = .040;  // the other modes' brake (force_limit::brakeMs)
constexpr unsigned retreatSearchCycles = 4;   // the shallowest point recurs every cycle

struct RetreatPlan {
    enum class Outcome {
        // The drawing is not extending at the planning horizon: the push is
        // already over, nothing to end.
        NotExtending,
        // The drawing itself stops extending sooner and shallower than a
        // brake would: it turns back (or rests) on its own.
        DrawingTurnsFirst,
        Planned,
        // No usable rest point or no valid limits: end playback as before.
        Unplanned
    };
    Outcome outcome = Outcome::Unplanned;
    Retreat retreat;
    double stopHeight = 0;  // normalized depth where the brake ends
    double restHeight = 0;  // normalized depth of the rest point
};

// Plans the carriage's way out of the drawing from the last accepted row:
// the drawing at `phase` with the clock at `rate` (cycles/s). `rateBound`
// and `rateAcceleration` bound how fast the clock can run during the brake.
// `lower` (deepest) and `upper` (shallowest) are the window in native
// steps. `maximumDeceleration` (steps/s²) is the drawing's acceleration
// budget; `rowSeconds` the planner's row; `marginSteps` how much shallower
// than the stop a rest point must be (1 mm, as for a streamed retraction).
// `effectMoving`: a vibration effect is moving the carriage. With the
// drawing itself at rest (a hold or a paused clock) the push is the
// effect's: the carriage then goes back from where it is, with no brake.
inline RetreatPlan planRetreat(const Waveform &curve, double phase, double rate, double rateBound,
                               double rateAcceleration, int32_t lower, int32_t upper,
                               double maximumDeceleration, double rowSeconds, double marginSteps,
                               bool effectMoving = false) {
    RetreatPlan out;
    const double span = static_cast<double>(upper) - lower;
    if (!(span > 0 && rate >= 0 && maximumDeceleration > 0 && rowSeconds > 0)) return out;
    const double height = curve.position(phase);
    const double speed = span * curve.phaseDerivative(phase, 1) * rate;  // extension, steps/s
    const bool effectOnly = effectMoving && speed == 0;
    if (!(speed > 0) && !effectOnly) {
        out.outcome = RetreatPlan::Outcome::NotExtending;
        return out;
    }
    double seconds = 0;
    if (!effectOnly) {
        seconds = std::max(speed / maximumDeceleration, retreatBrakeSeconds);
        seconds = std::ceil(seconds / rowSeconds - 1e-9) * rowSeconds;
    }
    out.stopHeight = height + .5 * speed * seconds / span;
    // Cells are monotone, so the drawing extends until its next stationary
    // knot. If that is shallower than the brake's stop, the drawing is
    // already turning: braking would only take the carriage deeper.
    bool turnsFirst = false;
    if (!effectOnly) {
        curve.visitKnots(phase, curve.knotCount(), [&](double, double knotHeight, auto stationary) {
            if (!stationary()) return false;
            turnsFirst = knotHeight < out.stopHeight;
            return true;
        });
    }
    if (turnsFirst) {
        out.outcome = RetreatPlan::Outcome::DrawingTurnsFirst;
        return out;
    }
    const double slope = curve.maximumSlope(span), curvature = curve.maximumCurvature(span),
                 third = curve.maximumThird(span);
    const double brakePhase = std::max(rate, rateBound) * seconds +
                              .5 * std::max(0., rateAcceleration) * seconds * seconds;
    const double deepest = out.stopHeight - std::max(0., marginSteps) / span;
    const double shallowest = curve.minimumHeight();
    double ahead = -1;
    curve.visitKnots(phase, curve.knotCount() * retreatSearchCycles,
                     [&](double distance, double knotHeight, auto stationary) {
        if (knotHeight > deepest && knotHeight > shallowest) return false;
        const double need = minimumReturnPhase(span * (out.stopHeight - knotHeight), slope, curvature, third);
        if (!(distance >= brakePhase + need) || !stationary()) return false;
        ahead = distance;
        out.restHeight = knotHeight;
        return true;
    });
    if (ahead < 0) return out;
    auto &r = out.retreat;
    r.stage = Retreat::Braking;
    r.position = upper - span * height;
    r.deceleration = seconds > 0 ? speed / seconds : 0;
    r.brakeLeft = seconds;
    r.to = upper - span * out.restHeight;
    r.phaseLeft = ahead;
    r.phaseSpan = 0;
    out.outcome = RetreatPlan::Outcome::Planned;
    return out;
}

}  // namespace drawn_pattern
