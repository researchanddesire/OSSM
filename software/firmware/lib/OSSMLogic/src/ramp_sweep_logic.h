#pragma once

// Tuning test: how the Stroke Engine's STEP/DIR profiles look at different
// values of the AIM servo's internal acceleration register (0x03).
//
// YZ-AIM manual v2.55, section IV.1 and the register table:
//   * below 60000 the drive puts its own acceleration/deceleration curve on
//     the external pulses, at that many (r/min)/s. The carriage then lags the
//     pulse count ("lag pulse phenomenon").
//   * 60000 to 60098: no internal curve; the last two digits are the
//     position feed-forward, 0 % to 98 % (more feed-forward, less lag).
//   * factory value 20000.
//
// Everything here is pure logic so it runs in the native tests. The firmware
// side is src/ossm/ramp_test/ramp_test.cpp.

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ramp_sweep {

constexpr uint16_t accelRegister = 0x03;
constexpr uint16_t factoryValue = 20000;
constexpr uint16_t noRampValue = 60000;
// The register's own range is 0 to 60098. Below 1000 (r/min)/s the carriage
// would take seconds to answer a reversal; the tests never go there.
constexpr uint16_t minimumValue = 1000;
constexpr uint16_t maximumValue = 60098;

inline bool valueAllowed(uint16_t value) {
    return value >= minimumValue && value <= maximumValue;
}

// The drive shapes the pulses with its own curve.
inline bool ramps(uint16_t value) { return value < noRampValue; }

// Position feed-forward in percent, or -1 below 60000.
inline int feedForwardPercent(uint16_t value) {
    return ramps(value) ? -1 : static_cast<int>(value - noRampValue);
}

// The internal ramp as a carriage acceleration, mm/s^2. Infinite when the
// drive follows the pulses without a curve.
inline float rampMmPerS2(uint16_t value, float mmPerRevolution) {
    if (!ramps(value)) return INFINITY;
    return static_cast<float>(value) / 60.0f * mmPerRevolution;
}

// How far past a reversal the carriage can run when the drive's own curve has
// to bring it from `peakMmS` to a stop: v^2 / 2a. 0 without a curve. A
// planning bound for skipping steps that could reach an end stop, not a
// prediction of what the trace will show.
inline float predictedOvershootMm(float peakMmS, uint16_t value, float mmPerRevolution) {
    const float accel = rampMmPerS2(value, mmPerRevolution);
    if (!std::isfinite(accel) || accel <= 0 || !std::isfinite(peakMmS)) return 0;
    return peakMmS * peakMmS / (2.0f * accel);
}

// Built-in Stroke Engine patterns, in StrokePatterns order.
constexpr uint8_t patternCount = 7;
inline const char *patternName(uint8_t pattern) {
    static const char *const names[patternCount] = {
        "Simple Stroke", "Teasing Pounding", "Robo Stroke", "Half'n'Half",
        "Deeper",        "Stop'n'Go",        "Insist"};
    return pattern < patternCount ? names[pattern] : "?";
}

struct Step {
    uint16_t value = 0;       // register 0x03
    uint8_t pattern = 0;      // StrokePatterns
    uint8_t speedPercent = 0; // Stroke Engine speed setting
};

enum class Program : uint8_t { Quick, RampSweep, FeedForward, Full, Count };

inline const char *programName(Program program) {
    switch (program) {
        case Program::Quick: return "Quick check";
        case Program::RampSweep: return "Ramp sweep";
        case Program::FeedForward: return "Feed-forward";
        case Program::Full: return "Full matrix";
        default: return "?";
    }
}

// Steps of a program. `original` is the drive's own value, which the quick
// check runs first as the reference. Returns the number written, at most
// `capacity`. The register value changes least often (outer loop), so each
// value is written once per program.
inline size_t buildPlan(Program program, uint16_t original, Step *out, size_t capacity) {
    size_t count = 0;
    auto add = [&](uint16_t value, uint8_t pattern, uint8_t speed) {
        if (count < capacity && valueAllowed(value)) out[count++] = Step{value, pattern, speed};
    };
    switch (program) {
        case Program::Quick: {
            const uint16_t values[] = {original, 10000, 30000, noRampValue};
            const uint8_t speeds[] = {30, 60, 90};
            for (uint16_t value : values)
                for (uint8_t speed : speeds) add(value, 0, speed);
            break;
        }
        case Program::RampSweep: {
            const uint16_t values[] = {5000, 10000, factoryValue, 30000, 45000, noRampValue};
            for (uint16_t value : values)
                for (uint8_t pattern = 0; pattern < patternCount; ++pattern) add(value, pattern, 50);
            break;
        }
        case Program::FeedForward: {
            const uint16_t values[] = {60000, 60025, 60050, 60075, 60098};
            const uint8_t patterns[] = {0, 2};  // Simple Stroke, Robo Stroke
            const uint8_t speeds[] = {40, 80};
            for (uint16_t value : values)
                for (uint8_t pattern : patterns)
                    for (uint8_t speed : speeds) add(value, pattern, speed);
            break;
        }
        case Program::Full: {
            const uint16_t values[] = {5000, 10000, factoryValue, 40000, noRampValue};
            const uint8_t speeds[] = {25, 50, 75};
            for (uint16_t value : values)
                for (uint8_t pattern = 0; pattern < patternCount; ++pattern)
                    for (uint8_t speed : speeds) add(value, pattern, speed);
            break;
        }
        default: break;
    }
    return count;
}

// The commanded position over the last moments, so an encoder reading that
// arrives late can be compared with where the pulses were when it was taken.
template <size_t N>
class CommandHistory {
  public:
    void reset() { used_ = 0; next_ = 0; }

    void push(uint32_t atMs, float mm) {
        at_[next_] = atMs;
        mm_[next_] = mm;
        next_ = (next_ + 1) % N;
        if (used_ < N) ++used_;
    }

    // The newest entry at or before `atMs`; false when none is that old.
    bool lookup(uint32_t atMs, float &mm) const {
        for (size_t i = 0; i < used_; ++i) {
            const size_t index = (next_ + N - 1 - i) % N;
            if (static_cast<int32_t>(atMs - at_[index]) >= 0) {
                mm = mm_[index];
                return true;
            }
        }
        return false;
    }

  private:
    uint32_t at_[N] = {};
    float mm_[N] = {};
    size_t used_ = 0;
    size_t next_ = 0;
};

// One step's comparison of commanded and measured position (both along the
// extension axis, mm). Lag is commanded minus measured.
class Recorder {
  public:
    void reset() { *this = Recorder(); }

    void add(float commandedMm, float measuredMm, float amps = NAN) {
        if (!std::isfinite(commandedMm) || !std::isfinite(measuredMm)) return;
        const float lag = commandedMm - measuredMm;
        ++samples_;
        sumSquares_ += static_cast<double>(lag) * lag;
        if (std::fabs(lag) > maxLag_) maxLag_ = std::fabs(lag);
        if (samples_ == 1) {
            commandedMin_ = commandedMax_ = commandedMm;
            measuredMin_ = measuredMax_ = measuredMm;
        } else {
            if (commandedMm < commandedMin_) commandedMin_ = commandedMm;
            if (commandedMm > commandedMax_) commandedMax_ = commandedMm;
            if (measuredMm < measuredMin_) measuredMin_ = measuredMm;
            if (measuredMm > measuredMax_) measuredMax_ = measuredMm;
        }
        if (std::isfinite(amps) && std::fabs(amps) > peakAmps_) peakAmps_ = std::fabs(amps);
    }

    uint32_t samples() const { return samples_; }
    float maxLagMm() const { return maxLag_; }
    float rmsLagMm() const {
        return samples_ ? static_cast<float>(std::sqrt(sumSquares_ / samples_)) : 0.0f;
    }
    // Signed: positive when the carriage went past the deepest commanded
    // point, negative when it fell short of it.
    float deepEndErrorMm() const { return samples_ ? measuredMax_ - commandedMax_ : 0.0f; }
    // Signed: positive when the carriage went past the shallowest commanded
    // point (towards home), negative when it fell short.
    float shallowEndErrorMm() const { return samples_ ? commandedMin_ - measuredMin_ : 0.0f; }
    float commandedMinMm() const { return commandedMin_; }
    float commandedMaxMm() const { return commandedMax_; }
    float measuredMinMm() const { return measuredMin_; }
    float measuredMaxMm() const { return measuredMax_; }
    float peakAmps() const { return peakAmps_; }

  private:
    uint32_t samples_ = 0;
    double sumSquares_ = 0;
    float maxLag_ = 0;
    float commandedMin_ = 0, commandedMax_ = 0;
    float measuredMin_ = 0, measuredMax_ = 0;
    float peakAmps_ = 0;
};

// The carriage is more than `limitMm` outside the band the pulses span.
inline bool excursion(float measuredMm, float bandMinMm, float bandMaxMm, float limitMm) {
    if (!std::isfinite(measuredMm)) return false;
    return measuredMm > bandMaxMm + limitMm || measuredMm < bandMinMm - limitMm;
}

// The speed a step runs at: its own, scaled by the knob (0-100 %).
inline float scaledSpeed(uint8_t stepSpeed, float knobPercent) {
    if (!std::isfinite(knobPercent) || knobPercent <= 0) return 0;
    if (knobPercent > 100) knobPercent = 100;
    return stepSpeed * knobPercent / 100.0f;
}

}  // namespace ramp_sweep
