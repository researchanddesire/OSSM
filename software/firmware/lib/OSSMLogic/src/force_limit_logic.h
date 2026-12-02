#pragma once

#include <cmath>
#include <cstdint>

// Force Limit ("Warm Up Mode"): pure logic, no hardware.
//
// An OSSM HAT reports the servo's current, which is proportional to the force
// the motor makes. The firmware never writes a torque limit to the drive, so
// the ceiling is enforced here from those readings:
//
//  1. Yield. A few consecutive readings above the ceiling end the stroke that
//     is running: the mode brakes and carries on with its next stroke, which
//     moves the other way.
//  2. Ease off. Every yield also lowers a speed scale that all modes apply to
//     the requested speed, so a pattern too fast for the ceiling slows down
//     until its own acceleration fits under it. The scale recovers once
//     strokes complete without a yield.
//
// Readings are a few milliseconds apart and braking takes distance, so the
// force passes the ceiling briefly before it drops. It is a ceiling the
// machine backs away from, not a hard mechanical limit.
namespace force_limit {

constexpr int offPercent = 100;      // No ceiling.
constexpr int warmUpPercent = 30;    // Where Warm Up Mode starts.

inline int clampPercent(float percent) {
    if (!std::isfinite(percent)) return offPercent;
    if (percent <= 0) return 0;
    if (percent >= offPercent) return offPercent;
    return static_cast<int>(std::lround(percent));
}

inline bool enabled(float percent) { return clampPercent(percent) < offPercent; }

// Motor current ceiling for a setting: linear from minimumAmps at 0 % to
// maximumAmps at 100 %. NAN when the setting is off or the range is invalid.
inline float ceilingAmps(float percent, float minimumAmps, float maximumAmps) {
    if (!enabled(percent) || !std::isfinite(minimumAmps) || !std::isfinite(maximumAmps) ||
        minimumAmps <= 0 || maximumAmps <= minimumAmps) return NAN;
    return minimumAmps + (maximumAmps - minimumAmps) * clampPercent(percent) / 100.0f;
}

// A yield is acted on by the mode's own task a few milliseconds later. One
// that waited longer than this belongs to a stroke that is already over.
constexpr uint32_t yieldLifetimeMs = 100;
inline bool yieldCurrent(uint32_t yieldAtMs, uint32_t nowMs) {
    return nowMs - yieldAtMs <= yieldLifetimeMs;
}

// Deceleration that stops within brakeSteps from speedHz, never gentler than
// the stroke's own ramp and never above the machine's limit.
inline uint32_t brakeAcceleration(uint32_t speedHz, uint32_t currentAcceleration,
                                  uint32_t brakeSteps, uint32_t maximumAcceleration) {
    if (brakeSteps == 0) brakeSteps = 1;
    uint64_t needed = uint64_t{speedHz} * speedHz / (2ULL * brakeSteps);
    if (needed < currentAcceleration) needed = currentAcceleration;
    if (maximumAcceleration != 0 && needed > maximumAcceleration) needed = maximumAcceleration;
    if (needed == 0) needed = 1;
    return static_cast<uint32_t>(needed);
}

// Ends the move that is running with a short, step-accurate ramp and puts
// the axis's own acceleration back. `keepWaiting` sleeps one tick and returns
// false to give up. The caller then issues its next move.
template <class Axis, class KeepWaiting>
void endStroke(Axis &axis, uint32_t brakeSteps, uint32_t maximumAcceleration, uint64_t owner,
               bool (*validator)(uint64_t), KeepWaiting keepWaiting) {
    if (!axis.isRunning()) return;
    const uint32_t ramp = axis.getAcceleration();
    axis.setAcceleration(static_cast<int32_t>(brakeAcceleration(
        axis.getSpeedInMilliHz() / 1000, ramp, brakeSteps, maximumAcceleration)));
    axis.applySpeedAcceleration();
    axis.stopMoveForOwner(owner, validator);
    while (axis.isRunning() && keepWaiting()) {}
    if (ramp > 0) axis.setAcceleration(static_cast<int32_t>(ramp));
}

// Stroke Engine's click cycle: Stroke(0) -> Depth(1) -> Sensation(2), plus
// Force(4) when a ceiling can be set. Buffer(3) belongs to Streaming.
inline int nextStrokeEngineControl(int current, bool force) {
    constexpr int stroke = 0, depth = 1, sensation = 2, forceControl = 4;
    if (current == stroke) return depth;
    if (current == depth) return sensation;
    if (current == sensation && force) return forceControl;
    return stroke;
}

struct Tuning {
    // Consecutive fresh readings above the ceiling before a yield.
    uint8_t tripSamples = 3;
    // Braking and the reversal that follows draw current of their own.
    uint32_t holdOffMs = 150;
    // Speed scale after a yield: scale * easeFactor - easeStep, floor 0.
    float easeFactor = 0.75f;
    float easeStep = 0.02f;
    // Recovery starts after this long without a yield.
    uint32_t recoverAfterMs = 2000;
    float recoverPerSecond = 0.10f;
    // No fresh reading for this long while a ceiling is set: stop.
    uint32_t staleMs = 250;
};

class Limiter {
  public:
    explicit Limiter(Tuning tuning = {}) : tuning_(tuning) {}

    // Forget everything; the speed scale returns to 1.
    void reset() {
        over_ = 0;
        scale_ = 1.0f;
        tripped_ = false;
        haveSample_ = false;
        stale_ = false;
    }

    // One reading. `sequence` identifies the physical sample: a repeated
    // sequence is the same reading and is ignored. Returns true when the
    // running stroke must end now.
    bool sample(uint32_t sequence, uint32_t nowMs, float amps, float ceiling) {
        if (!std::isfinite(ceiling) || ceiling <= 0) {
            reset();
            return false;
        }
        if (haveSample_ && sequence == lastSequence_) return false;
        haveSample_ = true;
        lastSequence_ = sequence;
        lastSampleAtMs_ = nowMs;
        stale_ = false;
        if (!std::isfinite(amps) || amps <= ceiling) {
            over_ = 0;
            return false;
        }
        if (over_ < UINT8_MAX) ++over_;
        if (over_ < tuning_.tripSamples) return false;
        if (tripped_ && nowMs - lastTripAtMs_ < tuning_.holdOffMs) return false;
        over_ = 0;
        tripped_ = true;
        lastTripAtMs_ = lastRecoverAtMs_ = nowMs;
        ++trips_;
        const float eased = scale_ * tuning_.easeFactor - tuning_.easeStep;
        scale_ = eased > 0 ? eased : 0;
        return true;
    }

    // Call regularly, with or without a new reading. `ceiling` as in sample().
    void tick(uint32_t nowMs, float ceiling) {
        if (!std::isfinite(ceiling) || ceiling <= 0) {
            reset();
            return;
        }
        // A ceiling that cannot be measured is not a ceiling: stop.
        stale_ = !haveSample_ || nowMs - lastSampleAtMs_ > tuning_.staleMs;
        if (scale_ >= 1.0f) return;
        if (tripped_ && nowMs - lastTripAtMs_ < tuning_.recoverAfterMs) {
            lastRecoverAtMs_ = nowMs;
            return;
        }
        const uint32_t elapsed = nowMs - lastRecoverAtMs_;
        lastRecoverAtMs_ = nowMs;
        scale_ += tuning_.recoverPerSecond * elapsed / 1000.0f;
        if (scale_ > 1.0f) scale_ = 1.0f;
    }

    // Multiply the requested speed by this.
    float speedScale() const { return stale_ ? 0.0f : scale_; }
    bool stale() const { return stale_; }
    uint32_t trips() const { return trips_; }

  private:
    Tuning tuning_;
    uint8_t over_ = 0;
    float scale_ = 1.0f;
    bool tripped_ = false;
    bool haveSample_ = false;
    bool stale_ = false;
    uint32_t lastSequence_ = 0;
    uint32_t lastSampleAtMs_ = 0;
    uint32_t lastTripAtMs_ = 0;
    uint32_t lastRecoverAtMs_ = 0;
    uint32_t trips_ = 0;
};

}  // namespace force_limit
