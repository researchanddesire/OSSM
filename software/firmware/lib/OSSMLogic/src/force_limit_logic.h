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
// square of the push), so a ceiling on it bounds the push at any given speed.
// It is the only load reading the drive offers. Where the firmware cannot
// lower the servo's own output cap (drive_cap_logic.h: a shared bus, a drive
// in serial control, the ALT board), the ceiling is enforced here from those
// readings, in one way:
//
//   Retract early. A few consecutive readings above the ceiling while the
//   carriage is extending end that stroke: the mode brakes and carries on
//   with its next stroke, the retraction. The stroke is shorter and nothing
//   else changes: the speed the user set is never reduced, and the machine
//   does not pause, stop or report an error.
//
// A retracting stroke is never cut short (that would send the carriage back
// in), and an extension yields at most once.
//
// Because the reading follows power, a fast pattern passes a low ceiling on
// every stroke with nothing in its way: its strokes are then all short. The
// user chooses between a higher ceiling and a lower speed; the firmware does
// not choose for them.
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

// The other way round, for the play screen's chart: where a reading sits on
// the setting's own 0-100 scale, so the trace meets the ceiling line exactly
// when the ceiling is reached.
inline int percentOfAmps(float amps, float minimumAmps, float maximumAmps) {
    if (!std::isfinite(amps) || !std::isfinite(minimumAmps) || !std::isfinite(maximumAmps) ||
        minimumAmps <= 0 || maximumAmps <= minimumAmps) return 0;
    const float share = (std::fabs(amps) - minimumAmps) / (maximumAmps - minimumAmps);
    if (share <= 0) return 0;
    if (share >= 1) return 100;
    return static_cast<int>(std::lround(100.0f * std::sqrt(share)));
}

// A yield is acted on by the mode's own task a few milliseconds later. One
// that waited longer than this belongs to a stroke that is already over.
constexpr uint32_t yieldLifetimeMs = 100;
inline bool yieldCurrent(uint32_t yieldAtMs, uint32_t nowMs) {
    return nowMs - yieldAtMs <= yieldLifetimeMs;
}

// Whether the mode that owns the motor acts on the stored yield (0 for
// none): it must be recent, and the carriage must still be extending. The
// stroke may have finished between the reading and the mode's own task; a
// retraction that has already begun is left alone.
inline bool yieldUsable(uint32_t yieldAtMs, uint32_t nowMs, bool extendingNow) {
    return yieldAtMs != 0 && yieldCurrent(yieldAtMs, nowMs) && extendingNow;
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

// The stroke a pattern runs after a yield must take the carriage back. A
// pattern's next stroke is normally its retraction. One that works a zone
// deeper than where the carriage stopped (Insist on its way in: its "out"
// position is still ahead) would push on instead; the carriage then goes
// back to where the extension that was cut short began, and the pattern
// carries on from there. Stroke Engine frame: extension counts up.
inline int32_t strokeAfterYield(int32_t patternTarget, int32_t stoppedAt, int32_t extensionStart) {
    if (patternTarget < stoppedAt) return patternTarget;
    return extensionStart < stoppedAt ? extensionStart : stoppedAt;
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

// Which way the carriage is travelling, from the step counter sampled every
// few milliseconds. Extension counts up in the Stroke Engine frame and down
// in the native frame (services/stepper.h); `extensionCountsUp` says which
// one the counter is in.
class TravelDirection {
  public:
    // A slow stroke moves less than one step in some samples: the direction
    // holds for `holdMs` without a step before it reads as stopped.
    // `maxStepsPerSecond` is the fastest the carriage can travel. A larger
    // step between two samples is the counter being set (a frame change, a
    // new reference), not travel, and gives no direction. 0 skips the check.
    explicit TravelDirection(uint32_t holdMs = 60, uint32_t maxStepsPerSecond = 0)
        : holdMs_(holdMs), maxStepsPerSecond_(maxStepsPerSecond) {}

    // Forget the counter: the next sample is only a reference.
    void reset() {
        have_ = false;
        direction_ = 0;
    }

    void sample(int32_t position, bool extensionCountsUp, uint32_t nowMs) {
        if (!have_ || extensionCountsUp != countsUp_) {
            // First sample, or the counter was translated into the other
            // frame (only done with the motor stopped): no movement to read.
            have_ = true;
            countsUp_ = extensionCountsUp;
            last_ = position;
            sampledAtMs_ = nowMs;
            direction_ = 0;
            return;
        }
        const int64_t moved = static_cast<int64_t>(position) - last_;
        const uint32_t elapsedMs = nowMs - sampledAtMs_;
        last_ = position;
        sampledAtMs_ = nowMs;
        if (moved == 0) {
            if (nowMs - movedAtMs_ > holdMs_) direction_ = 0;
            return;
        }
        if (maxStepsPerSecond_ > 0) {
            // Twice the top speed, with one sample period of slack for a
            // late timer.
            const uint64_t reach =
                static_cast<uint64_t>(maxStepsPerSecond_) * (elapsedMs + samplePeriodMs) * 2 / 1000;
            if (static_cast<uint64_t>(moved < 0 ? -moved : moved) > reach) {
                direction_ = 0;
                return;
            }
        }
        direction_ = ((moved > 0) == extensionCountsUp) ? 1 : -1;
        movedAtMs_ = nowMs;
    }

    bool extending() const { return direction_ > 0; }
    bool retracting() const { return direction_ < 0; }

  private:
    static constexpr uint32_t samplePeriodMs = 5;
    uint32_t holdMs_;
    uint32_t maxStepsPerSecond_;
    bool have_ = false;
    bool countsUp_ = false;
    int32_t last_ = 0;
    int8_t direction_ = 0;
    uint32_t movedAtMs_ = 0;
    uint32_t sampledAtMs_ = 0;
};

struct Tuning {
    // Consecutive fresh readings above the ceiling before a yield.
    uint8_t tripSamples = 3;
    // The first readings of an extension can still belong to the stroke
    // before it. Measured on the Test Rig (2026-12-03, 850 mm/s strokes of
    // 170 ms) the reading follows the motor within about 40 ms and is back
    // near zero through the turn-around, so a short wait is enough. A longer
    // one (100 ms was tried) ends a fast stroke too late to shorten it.
    uint32_t settleMs = 30;
    // A yield is taken and braked within this long (yieldLifetimeMs plus
    // brakeMs). An extension still running after it was not ended by the
    // mode, so it may yield again.
    uint32_t rearmMs = 150;
    // No fresh reading for this long while a ceiling is set: stop.
    uint32_t staleMs = 250;
};

class Limiter {
  public:
    explicit Limiter(Tuning tuning = {}) : tuning_(tuning) {}

    void reset() {
        over_ = 0;
        extending_ = false;
        yielded_ = false;
        haveSample_ = false;
        stale_ = false;
    }

    // One reading. `sequence` identifies the physical sample: a repeated
    // sequence is the same reading and is ignored. `extending` is the
    // carriage's direction now. Returns true when the running stroke must
    // end now and the mode must go on to its retraction.
    bool sample(uint32_t sequence, uint32_t nowMs, float amps, float ceiling, bool extending) {
        if (!std::isfinite(ceiling) || ceiling <= 0) {
            reset();
            return false;
        }
        if (!extending) {
            // Retracting or stopped: nothing to cut short, and the next
            // extension starts with a clean count.
            extending_ = false;
            yielded_ = false;
            over_ = 0;
        } else if (!extending_) {
            extending_ = true;
            extendingSinceMs_ = nowMs;
            over_ = 0;
        }
        if (haveSample_ && sequence == lastSequence_) return false;
        haveSample_ = true;
        lastSequence_ = sequence;
        lastSampleAtMs_ = nowMs;
        stale_ = false;
        if (yielded_ && nowMs - yieldedAtMs_ > tuning_.rearmMs) yielded_ = false;
        if (!extending_ || yielded_ || nowMs - extendingSinceMs_ < tuning_.settleMs ||
            !std::isfinite(amps) || amps <= ceiling) {
            over_ = 0;
            return false;
        }
        if (over_ < UINT8_MAX) ++over_;
        if (over_ < tuning_.tripSamples) return false;
        over_ = 0;
        // One yield per extension: the brake that follows is still an
        // extension, and its own current must not end the retraction too.
        yielded_ = true;
        yieldedAtMs_ = nowMs;
        ++trips_;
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
    }

    // Multiply the requested speed by this: 1, or 0 while a ceiling is set
    // and the readings are missing. Reaching the ceiling never changes it.
    float speedScale() const { return stale_ ? 0.0f : 1.0f; }
    bool stale() const { return stale_; }
    // Strokes ended early at the ceiling.
    uint32_t trips() const { return trips_; }

  private:
    Tuning tuning_;
    uint8_t over_ = 0;
    bool extending_ = false;
    bool yielded_ = false;
    bool haveSample_ = false;
    bool stale_ = false;
    uint32_t lastSequence_ = 0;
    uint32_t lastSampleAtMs_ = 0;
    uint32_t extendingSinceMs_ = 0;
    uint32_t yieldedAtMs_ = 0;
    uint32_t trips_ = 0;
};

// The play screen's force chart: one column every `columnMs`, each holding
// the highest reading (0-100, see percentOfAmps) since the column before it.
class Chart {
  public:
    static constexpr int columns = 80;
    static constexpr uint32_t columnMs = 33;

    void reset() {
        count_ = 0;
        peak_ = 0;
        started_ = false;
    }

    // Returns true when a column was completed and the picture changed (a
    // flat trace scrolling over itself looks the same).
    bool add(int percent, uint32_t nowMs) {
        const uint8_t value = percent < 0 ? 0 : percent > 100 ? 100 : static_cast<uint8_t>(percent);
        if (value > peak_) peak_ = value;
        if (!started_) {
            started_ = true;
            columnAtMs_ = nowMs;
            return false;
        }
        if (nowMs - columnAtMs_ < columnMs) return false;
        // A stalled caller leaves one gap, not a burst of repeated columns.
        columnAtMs_ = nowMs;
        bool flat = peak_ == 0;
        for (int index = 0; flat && index < count_; ++index) flat = values_[index] == 0;
        if (count_ == columns) {
            for (int index = 1; index < columns; ++index) values_[index - 1] = values_[index];
            --count_;
        }
        values_[count_++] = peak_;
        peak_ = 0;
        return !flat;
    }

    // Oldest first.
    const uint8_t *values() const { return values_; }
    int count() const { return count_; }

  private:
    uint8_t values_[columns] = {};
    uint8_t count_ = 0;
    uint8_t peak_ = 0;
    bool started_ = false;
    uint32_t columnAtMs_ = 0;
};

}  // namespace force_limit
