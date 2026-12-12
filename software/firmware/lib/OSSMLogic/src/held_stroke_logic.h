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
//      carriage (followTarget) and never passes the stroke's own end. A
//      carriage that is only slowed (trailing) is left to the stroke until
//      just before its end.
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
    // From the same reading, number `sequence`: how far the command was
    // ahead of the carriage at the reading's own time (the reading is some
    // tens of milliseconds old, and `steps` against the step counter of now
    // overstates the lead of a carriage at speed), the carriage's own speed,
    // + outwards, and how fast that speed is rising. NAN when not known.
    uint32_t sequence = 0;
    float lagSteps = NAN;
    float stepsPerSecond = NAN;
    float gainStepsPerSecond2 = NAN;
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
    // A carriage that something slows without stopping it is not pressing
    // (drive_cap::PressDetector wants it stalled), yet the pattern's
    // retraction would meet it the same way. It counts as slowed when it is
    // further behind the command than a free carriage gets (which trails by
    // about 17 ms of travel)...
    float trailingLagMm = 3.0f;
    float trailingSecondsOfSpeed = 0.03f;
    // ...and is moving at under this share of the stroke's top speed (a
    // motor at the end of its supply voltage trails a fast pattern by tens
    // of millimetres too, but at close to that speed)...
    float trailingShareOfSpeed = 0.5f;
    // ...and is not picking up speed, on this many readings in a row. A
    // free carriage that is behind has the servo at its cap and nothing
    // against it, so it is gaining speed hard: on 33 mm strokes at 600 mm/s
    // a bare carriage was 10 to 25 mm behind at 130 to 260 mm/s where the
    // command ended, gaining 4,500 to 30,000 mm/s2, while a carriage slowed
    // by something crept on at 30 to 40 mm/s within 1,400 mm/s2 of steady
    // (Test Rig Thailand, 2026-12-12).
    float trailingGainMmS2 = 1000.0f;
    uint8_t trailingSamples = 2;
    // A lead that is being taken out is aimed again when the carriage will
    // be this far short of where the move was aimed.
    float retargetMm = 0.5f;
    // A reading is about this old when it is used (a 43 Hz poll and the
    // reply's own length): a carriage at speed is that much further on.
    float readingAgeSeconds = 0.04f;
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

// The top speed a rest-to-rest move reaches: its set speed, or less when it
// is too short to get there.
inline float peakSpeed(float distance, float speed, float acceleration) {
    distance = std::fabs(distance);
    if (!(distance > 0) || !(speed > 0) || !(acceleration > 0)) return 0;
    const float reached = std::sqrt(distance * acceleration);
    return reached < speed ? reached : speed;
}

// Whether one reading shows the carriage slowed on its way out by something
// that does not stop it. `commandSpeed` is how fast the command is moving
// now and `strokePeakSpeed` the top speed of the stroke (peakSpeed).
inline bool trailing(const Carriage &carriage, float commandSpeed, float strokePeakSpeed, float stepsPerMm,
                     const Tuning &tuning = {}) {
    if (!carriage.known || !(stepsPerMm > 0) || !(strokePeakSpeed > 0)) return false;
    if (!std::isfinite(carriage.lagSteps) || !std::isfinite(carriage.stepsPerSecond) ||
        !std::isfinite(carriage.gainStepsPerSecond2) || !std::isfinite(commandSpeed))
        return false;
    const float free = tuning.trailingLagMm * stepsPerMm + tuning.trailingSecondsOfSpeed * std::fabs(commandSpeed);
    return carriage.lagSteps > free && carriage.stepsPerSecond < tuning.trailingShareOfSpeed * strokePeakSpeed &&
           carriage.gainStepsPerSecond2 < tuning.trailingGainMmS2 * stepsPerMm;
}

// The same over the readings of one stroke: slowed when enough of them in a
// row say so. Call it on every pass; a reading is counted once.
class Slowed {
  public:
    explicit Slowed(Tuning tuning = {}) : tuning_(tuning) {}

    void reset() {
        count_ = 0;
        have_ = false;
    }

    bool sample(const Carriage &carriage, float commandSpeed, float strokePeakSpeed, float stepsPerMm) {
        if (!carriage.known) {
            reset();
            return false;
        }
        if (have_ && carriage.sequence == last_) return slowed();
        have_ = true;
        last_ = carriage.sequence;
        if (trailing(carriage, commandSpeed, strokePeakSpeed, stepsPerMm, tuning_)) {
            if (count_ < UINT8_MAX) ++count_;
        } else {
            count_ = 0;
        }
        return slowed();
    }

    bool slowed() const { return count_ >= tuning_.trailingSamples; }

  private:
    Tuning tuning_;
    bool have_ = false;
    uint32_t last_ = 0;
    uint8_t count_ = 0;
};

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

// The move that takes the lead out: back to just ahead of the carriage (of
// where it will be, for one that is still creeping out), from rest to rest
// in `seconds`, but never faster or harder than the stroke
// itself ran (`strokeSpeed`, `strokeAcceleration`): the Force Limit sizes
// the servo's cap by how fast the pattern is, and this move is not the
// pattern. A long lead on a slow stroke therefore takes longer, and
// `seconds` in the answer says how long: the move starts that much before
// the turn (less for a carriage that is coming to meet it). `steps` is 0
// when there is nothing to take out.
struct Unwind {
    int32_t target = 0;
    int32_t steps = 0;
    uint32_t speed = 0;
    uint32_t acceleration = 0;
    float seconds = 0;
};

inline Unwind unwind(int32_t command, const Carriage &carriage, float stepsPerMm, float seconds,
                     float strokeSpeed, float strokeAcceleration, const Tuning &tuning = {}) {
    Unwind out;
    out.target = command;
    if (!(seconds >= 0.02f)) seconds = 0.02f;
    out.seconds = seconds;
    if (!carriage.known || !std::isfinite(carriage.steps) || !(stepsPerMm > 0)) return out;
    const float rest = tuning.restLeadMm * stepsPerMm;
    const float distance = static_cast<float>(command) - std::ceil(carriage.steps + rest);
    if (!(distance >= 1.0f)) return out;
    // A triangle: up for half the time and down for the other half.
    float speed = 2.0f * distance / seconds;
    float acceleration = 4.0f * distance / (seconds * seconds);
    if (strokeSpeed > 0 && strokeAcceleration > 0 && (speed > strokeSpeed || acceleration > strokeAcceleration)) {
        speed = strokeSpeed;
        acceleration = strokeAcceleration;
        out.seconds = drive_cap::moveSeconds(distance, speed, acceleration);
    }
    out.speed = speed < 1.0f ? 1U : static_cast<uint32_t>(std::ceil(speed));
    out.acceleration = acceleration < 1.0f ? 1U : static_cast<uint32_t>(std::ceil(acceleration));
    float part = distance;
    if (std::isfinite(carriage.stepsPerSecond) && carriage.stepsPerSecond > 0) {
        // The carriage is still creeping out and comes to meet the command.
        // Aimed at where it is now, the move would stop it short of where
        // rule 2 lets it get to, or (aimed again and again on the way)
        // would have to stop inside its own braking distance. So it is
        // aimed once, at where the two meet: the part of the lead the
        // command covers and what the carriage covers meanwhile make up the
        // whole.
        const float creep = carriage.stepsPerSecond;
        float low = 0.0f;
        float high = distance;
        for (int pass = 0; pass < 12; ++pass) {
            part = 0.5f * (low + high);
            const float carriageCovers =
                creep * (tuning.readingAgeSeconds + drive_cap::moveSeconds(part, speed, acceleration));
            if (part + carriageCovers < distance) low = part;
            else high = part;
        }
        part = std::floor(low);
        out.seconds = part >= 1.0f ? drive_cap::moveSeconds(part, speed, acceleration) : 0.02f;
        if (out.seconds < 0.02f) out.seconds = 0.02f;
    }
    if (!(part >= 1.0f)) return out;
    out.steps = static_cast<int32_t>(part);
    out.target = command - out.steps;
    return out;
}

// While the lead is being taken out: where that move should end now, or
// `target` when it stands. The move is only ever made longer (a carriage
// that slowed down, stopped or was pushed back will be short of where the
// move was aimed, `secondsLeft` from now): a move that is made shorter may
// have to stop inside its own braking distance, and the command would run
// past the carriage and come back.
inline int32_t unwindRetarget(int32_t command, int32_t target, const Carriage &carriage, float secondsLeft,
                              float stepsPerMm, const Tuning &tuning = {}) {
    if (!carriage.known || !std::isfinite(carriage.steps) || !(stepsPerMm > 0)) return target;
    float ahead = carriage.steps;
    if (std::isfinite(carriage.stepsPerSecond) && carriage.stepsPerSecond > 0)
        ahead += carriage.stepsPerSecond * (tuning.readingAgeSeconds + (secondsLeft > 0 ? secondsLeft : 0.0f));
    const float wanted = std::ceil(ahead + tuning.restLeadMm * stepsPerMm);
    if (!(wanted < static_cast<float>(target) - tuning.retargetMm * stepsPerMm)) return target;
    if (!(wanted < static_cast<float>(command))) return target;
    return static_cast<int32_t>(wanted);
}

// A stroke ran to its end with the carriage still held short of it (too
// little for a hold, or met in its last millimetres), or still slowed on
// its way there: the lead comes out before the retraction, as after a hold.
inline bool heldAtEnd(int32_t command, const Carriage &carriage, float stepsPerMm, bool slowed = false,
                      const Tuning &tuning = {}) {
    if (!carriage.known || !std::isfinite(carriage.steps) || !(stepsPerMm > 0)) return false;
    if (!(static_cast<float>(command) - carriage.steps > (tuning.restLeadMm + 0.25f) * stepsPerMm)) return false;
    return carriage.pressing || slowed;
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
