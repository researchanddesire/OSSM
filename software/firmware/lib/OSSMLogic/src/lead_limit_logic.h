#pragma once

// Warm Up Mode's lead limit: pure logic, no hardware. The firmware side is
// src/services/leadLimit.cpp and the procedure docs/warm-up-lead-limit.md.
//
// On STEP/DIR the pulses say where the carriage should be; the encoder says
// where it is. In Warm Up Mode the servo's output is capped, so a body in
// the way slows or stops the carriage while the pulses run on. Everything
// the pulses got ahead of the carriage is a move the servo still owes: when
// the body moves, the carriage makes it up at once, as a lunge.
//
// The Force Limit already ends a stroke once a *stopped* carriage trails by
// PressTuning::holdLagMm (drive_cap_logic.h). A carriage that is slowed but
// not stopped (a body that gives way, or shifts) is never "pressing", so
// nothing bounded how far the pulses could run ahead of it.
//
// The governor bounds it. Each telemetry reading gives the lead (commanded
// minus measured position at that reading, along the way the command is
// going); successive readings give how fast it is growing. The command may
// lead by `leadMm`, plus the trail a carriage at its speed has anyway (about
// 17 ms of travel with the drive's own gains, more with a softer
// Stiffness). The pulse speed is held at
//
//     carriage speed + gain x (allowed lead - lead)
//
// once the lead has come within `engageRoomMm` of the limit, and until that
// is at or above what the pattern asked for. It is eased there, not set: it
// falls and rises at most `fallMmS2`/`riseMmS2` and never goes under
// `floorShare` of the carriage's speed (bench, 2026-12-12: set outright, it
// stopped a capped Warm Up carriage about once a stroke and the carriage
// lunged after the command when it was let go; docs/warm-up-lead-limit.md). The carriage speed is measured
// from successive readings. A free carriage trails by 17 ms of travel and
// never comes near the limit, even on a steep ramp where the late readings
// (20 to 40 ms) make it look slower than the pulses: it is never governed.
// A slowed carriage gets a command that moves with it, `leadMm` ahead; a
// stopped one a command that comes to rest `leadMm` ahead. When the body
// moves away the carriage speeds up, and the command with it, at the move's
// own acceleration, back to the pattern's speed. Following the carriage's
// speed is what lets the gain stay low: a gain on the lead alone high
// enough to follow a moving carriage hunted between creep and full speed in
// the model. Predicting the carriage from the pulses (to engage later on a
// ramp) hunted too, so the engagement threshold does that job instead.
//
// The pulses slow at the move's own acceleration, so a carriage that stops
// dead at speed still sees the command run on by about its stopping
// distance (v^2 / 2a). That case is also the Force Limit's: a stopped
// carriage is "pressing", and once it trails by holdLagMm the stroke is
// braked at the machine's full acceleration (forceLimit::endStroke), waits,
// and retracts with the pattern. `leadMm` is kept above holdLagMm (3 mm) so
// that hold still fires; below it a blocked stroke would wait at the limit
// for as long as the body stayed.

#include <cmath>
#include <cstdint>

namespace lead_limit {

// Whether the lead is worked out at all. Only Warm Up Mode has a lead limit,
// and an image without it (hat_features.h) has no use for the lead but to show
// it (`lead stream`).
constexpr bool needed(bool warmUp, bool hasLimit, bool streaming) { return warmUp && (hasLimit || streaming); }

struct Tuning {
    // How far the command may lead the carriage, beyond its free trail.
    float leadMm = 4.0f;
    // How fast the command closes on that limit, per mm of room (1/s).
    float gainPerSecond = 10.0f;
    // Governing starts once the lead is this close to the limit.
    float engageRoomMm = 1.0f;
    // A free carriage trails its command by this much time of travel, times
    // the Stiffness lag scale (PressTuning::lagSecondsOfSpeed).
    float trailSecondsOfSpeed = 0.03f;
    // The slowest governed pulse speed. Never near 0: the pulse engine
    // queues whole steps, and at 0.1 mm/s (2 steps a second) a raised limit
    // waited up to 0.5 s for the next step while the carriage ran into the
    // stopped command (bench, 2026-12-12).
    float creepMmS = 1.0f;
    // Nor below this share of the carriage's own speed: the command eases
    // off a moving carriage instead of stopping dead in front of it.
    float floorShare = 0.5f;
    // The allowance is `leadMm` past the free lead plus this share of it, so
    // the margin grows with the speed's own trail (bench, Warm Up 376 mm/s:
    // a free carriage trailed 18 to 21 mm against an allowance of 22 and
    // was governed 81 % of the time).
    float marginShare = 0.3f;
    // How fast the limit may fall and rise (mm/s per second). Rising slowly
    // is what keeps a released command from lunging back to full speed.
    float fallMmS2 = 4000.0f;
    float riseMmS2 = 1500.0f;
    // After the command turns round, a capped carriage is still going the
    // old way for a while (on the bench the lead reached 32 to 47 mm there
    // with nothing in the way). Governing does not start while it is, for at
    // most `turnExcuseMs` after the turn.
    uint32_t turnExcuseMs = 600;
    // The carriage's measured speed is smoothed over about this long. In the
    // model, reading timestamps that jitter by 3 to 6 ms make the governed
    // pulse speed ripple about 20 % at 0.01 s (0.06 s: 10 %), but 0.03 s or
    // more lets the lead overshoot 9 mm instead of 7.7 when a body gives way.
    // `lead smooth` (development builds) tries other values on the bench.
    float speedSmoothingSeconds = 0.01f;
    // No new reading for this long: stop governing (do nothing blind).
    uint32_t staleMs = 60;
    // The free lead is also learned: readings where the carriage keeps up
    // with the pulses (at least `freeShare` of their speed, not governed)
    // are averaged over `learnSeconds`, and the allowance is `leadMm` past
    // the larger of that and the trail above. A low cap or a soft Stiffness
    // can leave a free carriage further behind than the trail says (on the
    // bench, 13 mm at Warm Up speed 15 %). Nothing is governed for the
    // first `graceMs` of motion in a session, so there is something to
    // learn from.
    float freeShare = 0.9f;
    float learnSeconds = 0.5f;
    float maxFreeLeadMm = 25.0f;
    uint32_t graceMs = 2500;

    static constexpr float minLeadMm = 3.5f;   // above holdLagMm
    static constexpr float maxLeadMm = 40.0f;
    static constexpr float minGain = 2.0f;
    static constexpr float maxGain = 40.0f;
};

// Keeps a tuning usable: lead in [minLeadMm, maxLeadMm], gain in
// [minGain, maxGain], creep > 0, rates >= 100 mm/s².
inline Tuning sanitized(Tuning t) {
    const Tuning d;
    if (!std::isfinite(t.leadMm)) t.leadMm = d.leadMm;
    if (t.leadMm < Tuning::minLeadMm) t.leadMm = Tuning::minLeadMm;
    if (t.leadMm > Tuning::maxLeadMm) t.leadMm = Tuning::maxLeadMm;
    if (!std::isfinite(t.gainPerSecond)) t.gainPerSecond = d.gainPerSecond;
    if (t.gainPerSecond < Tuning::minGain) t.gainPerSecond = Tuning::minGain;
    if (t.gainPerSecond > Tuning::maxGain) t.gainPerSecond = Tuning::maxGain;
    if (!std::isfinite(t.engageRoomMm) || t.engageRoomMm < 0) t.engageRoomMm = 0;
    if (t.engageRoomMm > t.leadMm) t.engageRoomMm = t.leadMm;
    if (!std::isfinite(t.trailSecondsOfSpeed) || t.trailSecondsOfSpeed < 0) t.trailSecondsOfSpeed = 0;
    if (t.trailSecondsOfSpeed > 0.5f) t.trailSecondsOfSpeed = 0.5f;
    if (!std::isfinite(t.creepMmS) || t.creepMmS <= 0) t.creepMmS = d.creepMmS;
    if (!std::isfinite(t.floorShare) || t.floorShare < 0) t.floorShare = 0;
    if (t.floorShare > 0.95f) t.floorShare = 0.95f;
    if (!std::isfinite(t.marginShare) || t.marginShare < 0) t.marginShare = 0;
    if (t.marginShare > 2) t.marginShare = 2;
    if (!std::isfinite(t.fallMmS2) || t.fallMmS2 < 100) t.fallMmS2 = 100;
    if (!std::isfinite(t.riseMmS2) || t.riseMmS2 < 100) t.riseMmS2 = 100;
    if (t.turnExcuseMs > 3000) t.turnExcuseMs = 3000;
    if (!std::isfinite(t.speedSmoothingSeconds) || t.speedSmoothingSeconds < 0) t.speedSmoothingSeconds = 0;
    if (t.speedSmoothingSeconds > 0.3f) t.speedSmoothingSeconds = 0.3f;
    if (!std::isfinite(t.freeShare) || t.freeShare < 0.5f) t.freeShare = 0.5f;
    if (t.freeShare > 1) t.freeShare = 1;
    if (!std::isfinite(t.learnSeconds) || t.learnSeconds < 0.05f) t.learnSeconds = 0.05f;
    if (!std::isfinite(t.maxFreeLeadMm) || t.maxFreeLeadMm < 0) t.maxFreeLeadMm = 0;
    if (t.graceMs > 30000) t.graceMs = 30000;
    return t;
}

struct Input {
    uint32_t nowMs = 0;
    // Warm Up Mode owns the motor on STEP/DIR and the pulse engine is
    // running a move that is not being braked.
    bool enabled = false;
    // A telemetry reading of the carriage: `sequence` changes with each new
    // one, `lagMm` is commanded minus measured at that reading, along the
    // extension axis (+ = further out).
    bool sampleValid = false;
    uint32_t sequence = 0;
    float lagMm = NAN;
    // That reading's measured position (same axis) and when it was taken.
    float measuredMm = NAN;
    uint32_t measuredAtMs = 0;
    // The pulse engine's speed now, signed along the extension axis.
    float commandedMmS = 0;
    // What the mode asked for (after the drive guard), > 0.
    float wantedMmS = 0;
    // Stiffness: a free carriage trails by this times the stock lag.
    float lagScale = 1;
};

struct Output {
    bool governing = false;
    // The pulse speed limit; 0 = none (the mode's own speed).
    float speedLimitMmS = 0;
    // The lead along the command's direction, and what is allowed now.
    float leadMm = 0;
    float allowedMm = 0;
    // The carriage's measured speed (smoothed, extension axis); NAN until
    // two readings are known.
    float carriageMmS = NAN;
    // The free lead learned so far (see Tuning::freeShare).
    float freeLeadMm = 0;
};

class Governor {
  public:
    // The defaults are sane as they stand (tested), so this one computes
    // nothing. The firmware's own governor is a global object, and before the
    // scheduler starts the floating-point unit can still be off.
    constexpr Governor() = default;
    explicit Governor(const Tuning &tuning) : tuning_(sanitized(tuning)) {}

    void setTuning(const Tuning &tuning) { tuning_ = sanitized(tuning); }
    const Tuning &tuning() const { return tuning_; }

    // A new session: forget the learned free lead and start the grace again.
    void restart() {
        reset();
        movingSeen_ = false;
        haveLearned_ = false;
        freeLead_ = 0;
    }

    void reset() {
        governing_ = false;
        haveSample_ = false;
        haveMeasured_ = false;
        carriage_ = NAN;
        direction_ = 0;
        limit_ = 0;
        moveDirection_ = 0;
        turning_ = false;
        last_ = Output{};
    }

    Output tick(const Input &in) {
        Output out;
        // The carriage's own speed, from each new reading.
        freshReading_ = in.sampleValid && (!haveSample_ || in.sequence != sequence_);
        if (in.sampleValid && std::isfinite(in.measuredMm) && (!haveSample_ || in.sequence != sequence_)) {
            if (haveMeasured_ && in.measuredAtMs != measuredAtMs_) {
                const float dt = static_cast<float>(in.measuredAtMs - measuredAtMs_) / 1000.0f;
                if (dt > 0 && dt < 0.2f) {
                    const float raw = (in.measuredMm - measuredMm_) / dt;
                    const float keep = tuning_.speedSmoothingSeconds / (tuning_.speedSmoothingSeconds + dt);
                    carriage_ = std::isfinite(carriage_) ? keep * carriage_ + (1 - keep) * raw : raw;
                } else {
                    carriage_ = NAN;
                }
            }
            haveMeasured_ = true;
            measuredMm_ = in.measuredMm;
            measuredAtMs_ = in.measuredAtMs;
        } else if (!in.sampleValid) {
            haveMeasured_ = false;
            carriage_ = NAN;
        }
        out.carriageMmS = carriage_;
        if (!in.enabled || !in.sampleValid || !std::isfinite(in.lagMm) || !std::isfinite(in.commandedMmS) ||
            !(in.wantedMmS > 0) || !std::isfinite(carriage_)) {
            noteSample(in);
            // What the lead is, for the record, while nothing is governed.
            if (in.sampleValid && std::isfinite(in.lagMm) && std::isfinite(in.commandedMmS) &&
                std::fabs(in.commandedMmS) > 0.05f) {
                const float dir = in.commandedMmS > 0 ? 1.0f : -1.0f;
                out.leadMm = in.lagMm * dir;
                if (out.leadMm > peakLeadMm_ && in.enabled) peakLeadMm_ = out.leadMm;
            }
            return release(out);
        }
        if (!noteSample(in)) return release(out);
        // Which way the command is going. At the creep speed the pulse
        // engine may read as stopped between steps: keep the last direction
        // while governing.
        constexpr float movingMmS = 0.05f;
        if (in.commandedMmS > movingMmS) direction_ = 1;
        else if (in.commandedMmS < -movingMmS) direction_ = -1;
        else if (!governing_) direction_ = 0;
        if (direction_ == 0) return release(out);
        // A turn-round: the command now goes the other way from the last move.
        if (direction_ != moveDirection_) {
            if (moveDirection_ != 0) {
                turning_ = true;
                turnAtMs_ = in.nowMs;
            }
            moveDirection_ = direction_;
        }

        const float dir = static_cast<float>(direction_);
        const float scale = std::isfinite(in.lagScale) && in.lagScale > 1 ? in.lagScale : 1.0f;
        // The carriage's speed along the command's way (see the top); one
        // pushed back counts as stopped.
        float carriage = carriage_ * dir;
        if (carriage < 0) carriage = 0;
        out.leadMm = in.lagMm * dir;
        const float pulse = std::fabs(in.commandedMmS);
        if (!movingSeen_) {
            movingSeen_ = true;
            movingSinceMs_ = in.nowMs;
        }
        const bool grace = in.nowMs - movingSinceMs_ < tuning_.graceMs;
        const float dtTick = governing_ && in.nowMs > lastTickMs_
                                 ? static_cast<float>(in.nowMs - lastTickMs_) / 1000.0f
                                 : 0.005f;
        lastTickMs_ = in.nowMs;
        // Learn the free lead from readings where the carriage keeps up.
        if (freshReading_ && !governing_ && pulse > 2.0f && carriage >= tuning_.freeShare * pulse &&
            out.leadMm > 0) {
            float dt = haveLearned_ ? static_cast<float>(in.measuredAtMs - learnedAtMs_) / 1000.0f : 1.0f;
            if (!(dt > 0)) dt = 0.02f;
            const float keep = tuning_.learnSeconds / (tuning_.learnSeconds + dt);
            freeLead_ = haveLearned_ ? keep * freeLead_ + (1 - keep) * out.leadMm : out.leadMm;
            if (freeLead_ > tuning_.maxFreeLeadMm) freeLead_ = tuning_.maxFreeLeadMm;
            haveLearned_ = true;
            learnedAtMs_ = in.measuredAtMs;
        }
        out.freeLeadMm = freeLead_;
        // The trail at the carriage's own speed, or what was learned:
        // easing the command changes neither, so the allowance cannot chase
        // the easing.
        float trail = tuning_.trailSecondsOfSpeed * scale * carriage;
        if (freeLead_ > trail) trail = freeLead_;
        out.allowedMm = tuning_.leadMm + trail * (1 + tuning_.marginShare);
        const float room = out.allowedMm - out.leadMm;
        float law = carriage + tuning_.gainPerSecond * room;
        // Ease off: never below a share of the carriage's own speed, nor the
        // creep speed.
        float floor = tuning_.floorShare * carriage;
        if (floor < tuning_.creepMmS) floor = tuning_.creepMmS;
        if (law < floor) law = floor;
        if (turning_ && (in.nowMs - turnAtMs_ > tuning_.turnExcuseMs || carriage_ * dir > -5.0f)) turning_ = false;
        if (!governing_) {
            if (grace || law >= in.wantedMmS || room > tuning_.engageRoomMm || turning_) {
                out.governing = false;
                out.speedLimitMmS = 0;
                if (out.leadMm > peakLeadMm_) peakLeadMm_ = out.leadMm;
                last_ = out;
                return out;
            }
            ++engagements_;
            governing_ = true;
            // Start from the pulses' own speed and slow from there.
            limit_ = pulse;
        }
        // Rate-limited both ways.
        const float down = limit_ - tuning_.fallMmS2 * dtTick;
        const float up = limit_ + tuning_.riseMmS2 * dtTick;
        float limit = law;
        if (limit < down) limit = down;
        if (limit > up) limit = up;
        if (limit < tuning_.creepMmS) limit = tuning_.creepMmS;
        limit_ = limit;
        if (grace || limit >= in.wantedMmS) {
            governing_ = false;
            out.governing = false;
            out.speedLimitMmS = 0;
        } else {
            out.governing = true;
            out.speedLimitMmS = limit;
        }
        if (out.leadMm > peakLeadMm_) peakLeadMm_ = out.leadMm;
        last_ = out;
        return out;
    }

    bool governing() const { return governing_; }
    const Output &last() const { return last_; }
    uint32_t engagements() const { return engagements_; }
    float peakLeadMm() const { return peakLeadMm_; }
    float freeLeadMm() const { return freeLead_; }
    void clearStats() {
        engagements_ = 0;
        peakLeadMm_ = 0;
    }

  private:
    // False when the reading has not changed for longer than staleMs.
    bool noteSample(const Input &in) {
        if (!in.sampleValid) return false;
        if (!haveSample_ || in.sequence != sequence_) {
            haveSample_ = true;
            sequence_ = in.sequence;
            sampleAtMs_ = in.nowMs;
            return true;
        }
        return in.nowMs - sampleAtMs_ <= tuning_.staleMs;
    }

    Output release(Output out) {
        governing_ = false;
        direction_ = 0;
        last_ = out;
        return out;
    }

    Tuning tuning_;
    bool governing_ = false;
    bool haveSample_ = false;
    uint32_t sequence_ = 0;
    uint32_t sampleAtMs_ = 0;
    int direction_ = 0;
    bool haveMeasured_ = false;
    float measuredMm_ = 0;
    uint32_t measuredAtMs_ = 0;
    float carriage_ = NAN;
    bool freshReading_ = false;
    float limit_ = 0;
    uint32_t lastTickMs_ = 0;
    int moveDirection_ = 0;
    bool turning_ = false;
    uint32_t turnAtMs_ = 0;
    bool movingSeen_ = false;
    uint32_t movingSinceMs_ = 0;
    bool haveLearned_ = false;
    uint32_t learnedAtMs_ = 0;
    float freeLead_ = 0;
    Output last_;
    uint32_t engagements_ = 0;
    float peakLeadMm_ = 0;
};

}  // namespace lead_limit
