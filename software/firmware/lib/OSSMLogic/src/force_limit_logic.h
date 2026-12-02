#pragma once

#include <cmath>
#include <cstdint>

// Force Limit ("Warm Up Mode"): pure logic, no hardware.
//
// An OSSM HAT reports the drive's current (AIM register 0x0F). Measured on the
// Test Rig it is the supply current, so it follows the electrical power the
// motor draws rather than its force: it stays near zero while a bare carriage
// accelerates hard at low speed, rises with speed cubed, and jumps to the
// drive's limit when the carriage is stalled. A push shows up in it as
// mechanical power (push x speed) plus winding heat (which grows with the
// square of the push), so a ceiling on it bounds the push at any given speed
// and also bounds how fast a pattern may run. It is the only load reading the
// drive offers. The firmware never writes a torque limit to the drive, so the
// ceiling is enforced here from those readings:
//
//  1. Yield. A few consecutive readings well above the ceiling end the stroke
//     that is running: the mode brakes and carries on with its next stroke,
//     which moves the other way. Readings only just above it trim the speed
//     and let the stroke finish.
//  2. Ease off. Every yield also lowers a speed scale that all modes apply to
//     the requested speed, so a pattern too fast for the ceiling slows down
//     until its own acceleration fits under it. The scale recovers once
//     strokes complete without a yield.
//
// Readings are a few milliseconds apart, the drive filters them, and braking
// takes distance, so the push passes the ceiling briefly before it drops. It
// is a ceiling the machine backs away from, not a hard mechanical limit.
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

// Supply current ceiling for a setting, from minimumAmps at 0 % to
// maximumAmps (the stalled reading) at 100 %. It grows with the square of the
// setting: at a standstill the reading is winding heat, which grows with the
// square of the push, so the percentage is roughly the share of the motor's
// strongest standstill push. NAN when the setting is off or the range is
// invalid.
inline float ceilingAmps(float percent, float minimumAmps, float maximumAmps) {
    if (!enabled(percent) || !std::isfinite(minimumAmps) || !std::isfinite(maximumAmps) ||
        minimumAmps <= 0 || maximumAmps <= minimumAmps) return NAN;
    const float share = clampPercent(percent) / 100.0f;
    return minimumAmps + (maximumAmps - minimumAmps) * share * share;
}

// A yield is acted on by the mode's own task a few milliseconds later. One
// that waited longer than this belongs to a stroke that is already over.
constexpr uint32_t yieldLifetimeMs = 100;
inline bool yieldCurrent(uint32_t yieldAtMs, uint32_t nowMs) {
    return nowMs - yieldAtMs <= yieldLifetimeMs;
}

// Deceleration that stops from speedHz within brakeMs, never gentler than the
// stroke's own ramp and never above the machine's limit. A fixed time rather
// than a fixed distance: a slow push stops within a millimetre or two, and a
// fast stroke is not slammed harder than its own turn-around.
inline uint32_t brakeAcceleration(uint32_t speedHz, uint32_t currentAcceleration,
                                  uint32_t brakeMs, uint32_t maximumAcceleration) {
    if (brakeMs == 0) brakeMs = 1;
    uint64_t needed = uint64_t{speedHz} * 1000ULL / brakeMs;
    if (needed < currentAcceleration) needed = currentAcceleration;
    if (maximumAcceleration != 0 && needed > maximumAcceleration) needed = maximumAcceleration;
    if (needed == 0) needed = 1;
    return static_cast<uint32_t>(needed);
}

// Ends the move that is running with a short (brakeMs), step-accurate ramp and puts
// the axis's own acceleration back. `keepWaiting` sleeps one tick and returns
// false to give up. The caller then issues its next move.
constexpr uint32_t brakeMs = 40;
template <class Axis, class KeepWaiting>
void endStroke(Axis &axis, uint32_t maximumAcceleration, uint64_t owner,
               bool (*validator)(uint64_t), KeepWaiting keepWaiting) {
    if (!axis.isRunning()) return;
    const uint32_t ramp = axis.getAcceleration();
    axis.setAcceleration(static_cast<int32_t>(brakeAcceleration(
        axis.getSpeedInMilliHz() / 1000, ramp, brakeMs, maximumAcceleration)));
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
    // The reading lags the motor by about a tenth of a second, and braking
    // and the reversal draw power of their own: wait before yielding again.
    uint32_t holdOffMs = 400;
    // Speed scale after a yield: multiplied by sqrt(ceiling / reading), kept
    // between these two, then lowered by easeStep (floor 0). A reading just
    // over the ceiling eases a little; one far over eases a lot.
    float easeMost = 0.6f;
    float easeLeast = 0.9f;
    float easeStep = 0.02f;
    // A reading only just over the ceiling (up to this ratio) trims the speed
    // by trimFactor and lets the stroke finish. Stroke-to-stroke scatter in
    // the reading is about a tenth, so without this a pattern running at the
    // ceiling would have a stroke cut short every few seconds.
    float yieldRatio = 1.15f;
    float trimFactor = 0.95f;
    // Recovery starts after this long without a yield.
    uint32_t recoverAfterMs = 2000;
    float recoverPerSecond = 0.10f;
    // The speed that last passed the ceiling will pass it again. Recovery is
    // quick up to holdRatio of that speed, creeps to nearRatio of it, and
    // crawls above that, so a pattern settles just under the ceiling instead
    // of bouncing off it.
    float holdRatio = 0.9f;
    float creepPerSecond = 0.01f;
    float nearRatio = 0.97f;
    float crawlPerSecond = 0.0025f;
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
        hold_ = 1.0f;
        near_ = 1.0f;
        lastCeiling_ = 0;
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
        raised(ceiling);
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
        hold_ = scale_ * tuning_.holdRatio;
        near_ = scale_ * tuning_.nearRatio;
        if (amps <= ceiling * tuning_.yieldRatio) {
            ++trims_;
            scale_ *= tuning_.trimFactor;
            return false;
        }
        ++trips_;
        float factor = std::sqrt(ceiling / amps);
        if (factor < tuning_.easeMost) factor = tuning_.easeMost;
        if (factor > tuning_.easeLeast) factor = tuning_.easeLeast;
        const float eased = scale_ * factor - tuning_.easeStep;
        scale_ = eased > 0 ? eased : 0;
        return true;
    }

    // Call regularly, with or without a new reading. `ceiling` as in sample().
    void tick(uint32_t nowMs, float ceiling) {
        if (!std::isfinite(ceiling) || ceiling <= 0) {
            reset();
            return;
        }
        raised(ceiling);
        // A ceiling that cannot be measured is not a ceiling: stop.
        stale_ = !haveSample_ || nowMs - lastSampleAtMs_ > tuning_.staleMs;
        if (scale_ >= 1.0f) return;
        if (tripped_ && nowMs - lastTripAtMs_ < tuning_.recoverAfterMs) {
            lastRecoverAtMs_ = nowMs;
            return;
        }
        const uint32_t elapsed = nowMs - lastRecoverAtMs_;
        lastRecoverAtMs_ = nowMs;
        const float rate = scale_ < hold_ ? tuning_.recoverPerSecond
                         : scale_ < near_ ? tuning_.creepPerSecond : tuning_.crawlPerSecond;
        scale_ += rate * elapsed / 1000.0f;
        if (scale_ > 1.0f) scale_ = 1.0f;
    }

    // Multiply the requested speed by this.
    float speedScale() const { return stale_ ? 0.0f : scale_; }
    bool stale() const { return stale_; }
    // Yields, and the smaller trims that let the stroke finish.
    uint32_t trips() const { return trips_; }
    uint32_t trims() const { return trims_; }

  private:
    // A raised ceiling makes the remembered speed out of date.
    void raised(float ceiling) {
        if (ceiling > lastCeiling_ * 1.02f) hold_ = near_ = 1.0f;
        lastCeiling_ = ceiling;
    }

    Tuning tuning_;
    uint8_t over_ = 0;
    float scale_ = 1.0f;
    float hold_ = 1.0f;
    float near_ = 1.0f;
    float lastCeiling_ = 0;
    bool tripped_ = false;
    bool haveSample_ = false;
    bool stale_ = false;
    uint32_t lastSequence_ = 0;
    uint32_t lastSampleAtMs_ = 0;
    uint32_t lastTripAtMs_ = 0;
    uint32_t lastRecoverAtMs_ = 0;
    uint32_t trips_ = 0;
    uint32_t trims_ = 0;
};

}  // namespace force_limit
