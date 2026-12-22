#pragma once

// Live tune (Drive Tuning Lab, docs/drive-tuning-lab.md): the three loop
// gains changed while the carriage strokes, so they can be felt. Pure rules,
// native tests in test/test_live_tune.
//
// Writes while moving are not yet proven safe on hardware
// (stiffness::liveWritesKnownSafe, docs/stiffness.md test 4), so each write
// moves a register at most `maxRatio` from what the drive holds, and the
// change in following error around every write is measured: a write that
// makes the carriage jump stops the stroke and puts the drive back.

#include <cmath>
#include <cstdint>

#include "drive_tuning_logic.h"

namespace live_tune {

// One write changes a gain by at most this factor up or down; a bigger
// change takes several writes, one per `writeGapMs`. Live tune's default
// step is smaller (Settings::ratio); this is the largest it may be set to.
constexpr float maxRatio = 1.5f;
constexpr uint32_t writeGapMs = 300;
// A knob change is written once the knob has rested this long.
constexpr uint32_t knobRestMs = 150;
// The jump measure: the largest change in following error between two
// readings this long before and after a write.
constexpr uint32_t jumpWindowMs = 200;
// A write whose jump exceeds the steady jitter by this much stops the stroke.
constexpr float stopJumpMm = 2.0f;
// Test 4's pass rule: no write jumps more than this.
constexpr float passJumpMm = 1.0f;

// What the bench can change over serial (`livetune ratio|trip|dwell|where`).
// Bench run 2026-12-12 (23.2 V, 60 mm strokes): writes mid-stroke jumped
// up to 1.1 mm at 40 mm/s and 2.2 mm at 120 mm/s (7 of 14 over 1 mm), so
// by default a write waits for a turn-round, where the carriage stands
// still, and its jump is judged there before the next stroke starts.
struct Settings {
    float ratio = 1.25f;      // most change per write (1.05 to maxRatio)
    float tripMm = 2.0f;      // a jump over this stops the stroke (0.5 to 20)
    uint32_t dwellMs = 0;     // extra pause at every turn-round (0 to 2000)
    bool atTurns = true;      // write only at turn-rounds (false: anywhere)
};
inline float clampRatio(float r) {
    if (!std::isfinite(r) || r < 1.05f) return 1.05f;
    return r > maxRatio ? maxRatio : r;
}
inline float clampTrip(float mm) {
    if (!std::isfinite(mm) || mm < 0.5f) return 0.5f;
    return mm > 20.0f ? 20.0f : mm;
}
inline uint32_t clampDwell(int32_t ms) {
    if (ms < 0) return 0;
    return ms > 2000 ? 2000u : static_cast<uint32_t>(ms);
}

// Whether a write may go out now: at a turn-round (the stroke's move has
// ended and the next has not started) or, with atTurns false, anywhere.
inline bool mayWrite(const Settings &settings, bool atTurnRound) {
    return atTurnRound || !settings.atTurns;
}

// Stroke speed range on the wired remote and serial, mm/s.
constexpr float minSpeedMmS = 10.0f;
constexpr float maxSpeedMmS = 250.0f;
constexpr float defaultSpeedMmS = 80.0f;

inline float clampSpeed(float mmS) {
    if (!std::isfinite(mmS)) return defaultSpeedMmS;
    if (mmS < minSpeedMmS) return minSpeedMmS;
    if (mmS > maxSpeedMmS) return maxSpeedMmS;
    return mmS;
}

// The registers live tune may change: the three loop gains only (never
// 0x03 or 0x18 while moving).
inline bool liveRegister(uint16_t reg) {
    return reg == drive_tuning::positionGainRegister || reg == drive_tuning::speedGainRegister ||
           reg == drive_tuning::speedIntegralRegister;
}

// The next value to write on the way from `held` to `wanted`: at most
// `ratio` (clamped to 1.05..maxRatio) away from `held`, shaped (range,
// parity) as the layer writes it. `held` itself when there is nothing to
// write.
inline uint16_t stepToward(uint16_t reg, uint16_t held, int32_t wanted, uint16_t original,
                           float ratio = maxRatio) {
    if (!liveRegister(reg) || held == 0) return held;
    const uint16_t target = drive_tuning::shapeForPlay(reg, wanted, original);
    if (target == held) return held;
    int32_t next = target;
    ratio = clampRatio(ratio);
    const float up = held * ratio;
    const float down = held / ratio;
    if (next > up) next = static_cast<int32_t>(std::floor(up));
    if (next < down) next = static_cast<int32_t>(std::ceil(down));
    uint16_t shaped = drive_tuning::shapeForPlay(reg, next, original);
    // Parity rounding can land back on `held`: move one parity step on.
    if (shaped == held) {
        const int32_t step = drive_tuning::keepsParity(reg) ? 2 : 1;
        shaped = drive_tuning::shapeForPlay(reg, target > held ? held + step : held - step, original);
    }
    return shaped;
}

// Change in following error around a write: the largest change between
// consecutive readings in the window before the write (the steady jitter
// at this speed) and after it.
class JumpMeter {
  public:
    // A following-error reading (mm, command minus carriage).
    void sample(float errorMm, uint32_t nowMs) {
        if (!std::isfinite(errorMm)) return;
        if (have_) {
            const float change = std::fabs(errorMm - last_);
            if (armed_) {
                if (static_cast<int32_t>(nowMs - writeMs_) <= static_cast<int32_t>(jumpWindowMs)) {
                    if (change > after_) after_ = change;
                } else {
                    done_ = true;
                    armed_ = false;
                }
            } else {
                // Steady jitter: decays so a turn-round long ago does not
                // hide a jump now.
                before_ = std::fmax(change, before_ * 0.9f);
            }
        }
        last_ = errorMm;
        have_ = true;
    }
    // A write went out now.
    void wrote(uint32_t nowMs) {
        writeMs_ = nowMs;
        after_ = 0;
        armed_ = true;
        done_ = false;
        baseline_ = before_;
    }
    // The window after the last write has closed: its numbers are final.
    bool done() const { return done_; }
    void clearDone() { done_ = false; }
    bool measuring() const { return armed_; }
    float baselineMm() const { return baseline_; }
    float afterMm() const { return after_; }
    // How much more the error moved after the write than it did before.
    float jumpMm() const { return std::fmax(0.0f, after_ - baseline_); }
    bool stops(float tripMm = stopJumpMm) const { return jumpMm() > tripMm; }

  private:
    float last_ = 0;
    bool have_ = false;
    bool armed_ = false;
    bool done_ = false;
    uint32_t writeMs_ = 0;
    float before_ = 0;
    float baseline_ = 0;
    float after_ = 0;
};

// What the knob turns to for each register: 0x07/0x05 in percent of the
// drive's own value (1-400 %), 0x06 in ms (its whole range).
struct KnobRange {
    int32_t minimum;
    int32_t maximum;
};
inline KnobRange knobRange(uint16_t reg) {
    if (reg == drive_tuning::speedIntegralRegister) {
        const auto r = drive_tuning::rangeOf(reg);
        return {r.minimum, r.maximum};
    }
    return {1, 400};
}
inline int32_t knobToValue(uint16_t reg, int32_t knob, uint16_t original) {
    if (reg == drive_tuning::speedIntegralRegister) return knob;
    return static_cast<int32_t>(std::lround(original * knob / 100.0f));
}
inline int32_t valueToKnob(uint16_t reg, uint16_t value, uint16_t original) {
    const KnobRange r = knobRange(reg);
    int32_t knob = reg == drive_tuning::speedIntegralRegister || original == 0
                       ? value
                       : static_cast<int32_t>(std::lround(100.0f * value / original));
    if (knob < r.minimum) knob = r.minimum;
    if (knob > r.maximum) knob = r.maximum;
    return knob;
}

}  // namespace live_tune
