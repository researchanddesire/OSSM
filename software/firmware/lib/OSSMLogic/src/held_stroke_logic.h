#pragma once

#include <cmath>
#include <cstdint>

#include "drive_cap_logic.h"

// A stroke held at the Force Limit, and how the pattern takes the carriage
// back from it: pure logic, no hardware.
//
// With the limit enforced in the motor (drive_cap_logic.h) a carriage that
// meets something stops there and presses at the servo's cap, and the mode
// stops feeding steps a few millimetres ahead of it. What follows used to be
// abrupt: the mode waited until the pattern would have come back to that
// point and then ran the retraction at the pattern's own speed. The command
// first had to travel back through the millimetres it was ahead, so it was
// already at speed when it reached the carriage, and the carriage was picked
// up from standstill at that speed.
//
// The rules now (AJ, 2026-12-12), for a pattern stroke on its way out:
//
//   1. It runs at the speed that is set until the carriage meets something.
//   2. While the stroke the pattern asked for would still be travelling out,
//      the carriage goes on pressing at the cap, and goes on out if what
//      holds it gives way: the command stays a short lead ahead of the
//      carriage (followTarget) and never passes the stroke's own end.
//   3. When that stroke would have turned round, the carriage turns round
//      too, wherever it is. It never stands still, or pushes, while the
//      pattern is on its way back.
//   4. The way back is shorter than the pattern's, so it is run slower: the
//      pattern's own retraction scaled down to the distance that is left
//      (retraction), which starts from rest and ends where and when the
//      pattern's would have. Just before the turn the lead is taken out
//      (unwind), so the retraction starts at the carriage and not ahead of
//      it.
//
// Distances are in steps and times in seconds unless a name says otherwise;
// speed and acceleration only have to match the distances.
namespace held_stroke {

// Where the carriage is, as the servo's encoder reports it, in the step
// counter's own frame. `known` is false when the limit is not enforced in the
// motor or no reading is at hand; nothing here is used then.
struct Carriage {
    bool known = false;
    bool pressing = false;  // held short of the commanded position
    float steps = 0;
};

struct Tuning {
    // While held: the carriage has come this close to the command, so it is
    // giving way...
    float followBelowMm = 1.25f;
    // ...and the command goes on ahead of it by this much. Under
    // drive_cap::PressTuning::holdLagMm, so a follow is not taken for a new
    // hold, and well over releaseLagMm, so the carriage still reads as held.
    float followLeadMm = 2.5f;
    // What is left of the lead when the pattern turns round: the command at
    // the carriage, and still on the pressing side of it.
    float restLeadMm = 0.25f;
    // The lead is taken out over this long, ending at the turn; less for a
    // stroke that is itself short (unwindShareOfStroke of its duration).
    float unwindSeconds = 0.12f;
    float unwindShareOfStroke = 0.2f;
    // A retraction that starts late is run in the time that is left, but in
    // no less than this share of the pattern's own: beyond that it arrives
    // late instead.
    float leastShareOfTime = 0.25f;
};

// Time a ramped move still needs when it is travelling at its cruise speed
// (a move whose settings changed on the way): the rest at that speed and the
// ramp down, or the ramp down alone when the end is that close.
inline float cruisingSeconds(float remaining, float speed, float acceleration) {
    remaining = std::fabs(remaining);
    if (!(remaining > 0) || !(speed > 0) || !(acceleration > 0)) return 0;
    const float rampDistance = speed * speed / (2.0f * acceleration);
    if (remaining <= rampDistance) return std::sqrt(2.0f * remaining / acceleration);
    return (remaining - rampDistance) / speed + speed / acceleration;
}

// While held and before the turn: where the command goes on to when the
// carriage has given way, or `command` when it stays where it is.
inline int32_t followTarget(int32_t command, const Carriage &carriage, int32_t strokeEnd, float stepsPerMm,
                            const Tuning &tuning = {}) {
    if (!carriage.known || !std::isfinite(carriage.steps) || !(stepsPerMm > 0)) return command;
    const float lead = static_cast<float>(command) - carriage.steps;
    if (!(lead < tuning.followBelowMm * stepsPerMm)) return command;
    float target = std::floor(carriage.steps + tuning.followLeadMm * stepsPerMm + 0.5f);
    if (target > static_cast<float>(strokeEnd)) target = static_cast<float>(strokeEnd);
    return target > static_cast<float>(command) ? static_cast<int32_t>(target) : command;
}

// How long the lead is given to come out, for a stroke of this duration.
inline float unwindSeconds(float strokeSeconds, const Tuning &tuning = {}) {
    float seconds = tuning.unwindSeconds;
    if (std::isfinite(strokeSeconds) && strokeSeconds > 0 && strokeSeconds * tuning.unwindShareOfStroke < seconds)
        seconds = strokeSeconds * tuning.unwindShareOfStroke;
    return seconds < 0.02f ? 0.02f : seconds;
}

// The move that takes the lead out: back to just ahead of the carriage, from
// rest to rest in `seconds`. `steps` is 0 when there is nothing to take out.
struct Unwind {
    int32_t target = 0;
    int32_t steps = 0;
    uint32_t speed = 0;
    uint32_t acceleration = 0;
};

inline Unwind unwind(int32_t command, const Carriage &carriage, float stepsPerMm, float seconds,
                     const Tuning &tuning = {}) {
    Unwind out;
    out.target = command;
    if (!carriage.known || !std::isfinite(carriage.steps) || !(stepsPerMm > 0)) return out;
    const float target = std::ceil(carriage.steps + tuning.restLeadMm * stepsPerMm);
    const float distance = static_cast<float>(command) - target;
    if (!(distance >= 1.0f)) return out;
    if (!(seconds >= 0.02f)) seconds = 0.02f;
    out.target = static_cast<int32_t>(target);
    out.steps = command - out.target;
    // A triangle: up for half the time and down for the other half.
    const float speed = 2.0f * distance / seconds;
    const float acceleration = 4.0f * distance / (seconds * seconds);
    out.speed = speed < 1.0f ? 1U : static_cast<uint32_t>(std::ceil(speed));
    out.acceleration = acceleration < 1.0f ? 1U : static_cast<uint32_t>(std::ceil(acceleration));
    return out;
}

// A stroke ran to its end with the carriage still held short of it (too
// little for a hold, or met in its last millimetres): the lead comes out
// before the retraction, as after a hold.
inline bool heldAtEnd(int32_t command, const Carriage &carriage, float stepsPerMm, const Tuning &tuning = {}) {
    return carriage.known && carriage.pressing && std::isfinite(carriage.steps) && stepsPerMm > 0 &&
           static_cast<float>(command) - carriage.steps > (tuning.restLeadMm + 0.25f) * stepsPerMm;
}

// The retraction after a held stroke. The pattern's own would cover
// `idealDistance` at `speed` and `acceleration`; the carriage has `distance`
// to go and starts `lateSeconds` after the pattern turned round. Speed and
// acceleration are scaled so that the move has the pattern's shape, starts
// from rest and ends when the pattern's would, and never above the pattern's
// own: a carriage with further to go, or too little time, arrives late
// rather than fast.
struct Retraction {
    float speedScale = 1.0f;
    float accelerationScale = 1.0f;
};

inline Retraction retraction(float idealDistance, float distance, float speed, float acceleration,
                             float lateSeconds, const Tuning &tuning = {}) {
    Retraction out;
    idealDistance = std::fabs(idealDistance);
    distance = std::fabs(distance);
    if (!(idealDistance > 0) || !(distance > 0) || !(speed > 0) || !(acceleration > 0)) return out;
    const float whole = drive_cap::moveSeconds(idealDistance, speed, acceleration);
    if (!(whole > 0)) return out;
    float left = whole - (std::isfinite(lateSeconds) && lateSeconds > 0 ? lateSeconds : 0.0f);
    if (left < whole * tuning.leastShareOfTime) left = whole * tuning.leastShareOfTime;
    const float shorter = distance / idealDistance;
    const float sooner = whole / left;
    out.speedScale = shorter * sooner;
    out.accelerationScale = shorter * sooner * sooner;
    if (!(out.speedScale < 1.0f)) out.speedScale = 1.0f;
    if (!(out.accelerationScale < 1.0f)) out.accelerationScale = 1.0f;
    return out;
}

// A speed or acceleration under a scale, never below one step.
inline int scaled(int value, float scale) {
    if (!(scale < 1.0f) || value <= 1) return value;
    const float result = std::ceil(static_cast<float>(value) * (scale > 0 ? scale : 0.0f));
    return result < 1.0f ? 1 : static_cast<int>(result);
}

}  // namespace held_stroke
