#pragma once

#include <cmath>
#include <cstdint>
#include <algorithm>

// Pure logic extracted from src/ossm/homing/homing.cpp.
// No hardware dependencies — testable on native platform.

namespace homing_logic {

/// Check if measured current exceeds the sensorless homing threshold.
/// homing.cpp lines 98-99
inline bool isCurrentOverLimit(float currentReading, float offset,
                               float threshold) {
    return (currentReading - offset) > threshold;
}

enum class SeekResult { Seeking, Contact, TravelEnded, TimedOut };

// Legacy ADC homing only recognizes contact during a live seek. Current that
// rises after the last step cannot establish an end-stop position.
inline SeekResult evaluateSensorlessSeek(bool timedOut, bool running,
                                         float currentRise, float threshold) {
    if (timedOut) return SeekResult::TimedOut;
    if (!running) return SeekResult::TravelEnded;
    if (isCurrentOverLimit(currentRise, 0, threshold)) return SeekResult::Contact;
    return SeekResult::Seeking;
}

/// Calculate the measured stroke from the stepper's current position,
/// clamped to the maximum physical stroke.
/// homing.cpp lines 116-118
inline float calculateMeasuredStroke(int32_t currentPosition,
                                     float maxStrokeSteps) {
    return std::min(static_cast<float>(std::abs(currentPosition)),
                    maxStrokeSteps);
}

// The first pass returns along its measured travel to set up the second
// seek. After the final pass, zero is the retracted, backed-off reference.
// Negative logical positions extend from that reference into calibrated travel.
inline int32_t calculatePostHomingPosition(int16_t sign, float measuredStrokeSteps,
                                           float extensionMm, float stepsPerMm) {
    if (!std::isfinite(measuredStrokeSteps) || measuredStrokeSteps <= 0) return 0;
    if (sign < 0) return static_cast<int32_t>(measuredStrokeSteps);
    if (!std::isfinite(extensionMm) || extensionMm <= 0 ||
        !std::isfinite(stepsPerMm) || stepsPerMm <= 0) return 0;
    const float extensionSteps = std::min(measuredStrokeSteps, extensionMm * stepsPerMm);
    return -static_cast<int32_t>(extensionSteps);
}

// A servo that was left pressing on something goes on pressing after the
// processor restarts: it keeps its STEP target, enable pin or not. A homing
// pass that starts like that reads the press as an end stop on its first
// sample. Before a pass, step away from the press until the reading at rest
// falls, then seek. The contact thresholds are not involved.
struct UnloadTuning {
    // At rest above this, the servo is pushing on something. A 57AIM30
    // reads 0.004 A free and 1.3 to 2.5 A left pressing on a stop; one
    // 0.5 mm step away brought 2.52 A down to 0.13 A within 150 ms
    // (Test Rig Thailand, 2026-12-10).
    float loadedAmps = 0.3f;
    float stepMm = 0.5f;
    // The furthest it goes from where it stood, either way.
    float limitMm = 20.0f;
    // A reading this far above the one a sweep began with: the steps go
    // into the load, not away from it.
    float risingAmps = 0.2f;
};

// Feed it one reading taken at rest; do what it answers; feed it the next
// reading once the move has settled. It sweeps away from the push first (the
// drive's output says which way it pushes), takes the steps back if that does
// not free the carriage, and tries the other way once: the output's sign
// follows the encoder's direction, which a machine may have the other way
// round.
class RestUnload {
  public:
    enum class Action : uint8_t { Proceed, Move, Fail };
    struct Step {
        Action action;
        // Where to stand next, in millimetres from where the carriage
        // stood at the first reading. Positive is the way a positive
        // output pushes.
        float offsetMm;
    };

    // contactAmps is the pass's own end-stop threshold. A load that
    // neither way frees but that reads below it cannot be taken for a
    // stop, so the pass may start; at or above it the pass would fail.
    explicit RestUnload(float contactAmps, UnloadTuning tuning = {})
        : contactAmps_(contactAmps), tuning_(tuning) {}

    Step next(float currentAmps, float outputPercent) {
        if (phase_ == Phase::Finished) return {result_, offsetMm()};
        if (!std::isfinite(currentAmps) || !std::isfinite(outputPercent) ||
            !validTuning())
            return finish(Action::Fail);
        if (phase_ == Phase::Returning) {
            // Back where it stood, the steps of a failed sweep taken back.
            steps_ = 0;
            if (currentAmps <= tuning_.loadedAmps) return finish(Action::Proceed);
            if (sweeps_ >= 2)
                return finish(currentAmps < contactAmps_ ? Action::Proceed
                                                         : Action::Fail);
            direction_ = -direction_;
            return beginSweep(currentAmps);
        }
        if (currentAmps <= tuning_.loadedAmps) return finish(Action::Proceed);
        if (phase_ == Phase::Start) {
            direction_ = outputPercent >= 0 ? -1 : 1;
            return beginSweep(currentAmps);
        }
        const bool intoLoad = currentAmps >= sweepStartAmps_ + tuning_.risingAmps;
        const bool atLimit =
            static_cast<float>(steps_ + 1) * tuning_.stepMm > tuning_.limitMm + 1e-4f;
        if (!intoLoad && !atLimit) {
            ++steps_;
            return {Action::Move, offsetMm()};
        }
        phase_ = Phase::Returning;
        return {Action::Move, 0};
    }

    // True once it has asked for a move: the carriage was loaded at rest.
    bool wasLoaded() const { return sweeps_ > 0; }
    // Where it stands (or was last sent), from where it stood at first.
    float offsetMm() const {
        return static_cast<float>(direction_) * static_cast<float>(steps_) *
               tuning_.stepMm;
    }

  private:
    enum class Phase : uint8_t { Start, Sweeping, Returning, Finished };

    bool validTuning() const {
        return std::isfinite(contactAmps_) && tuning_.loadedAmps >= 0 &&
               tuning_.stepMm > 0 && tuning_.limitMm >= tuning_.stepMm &&
               tuning_.risingAmps > 0;
    }
    Step beginSweep(float currentAmps) {
        phase_ = Phase::Sweeping;
        ++sweeps_;
        sweepStartAmps_ = currentAmps;
        steps_ = 1;
        return {Action::Move, offsetMm()};
    }
    Step finish(Action result) {
        phase_ = Phase::Finished;
        result_ = result;
        return {result_, offsetMm()};
    }

    float contactAmps_;
    UnloadTuning tuning_;
    Phase phase_ = Phase::Start;
    Action result_ = Action::Proceed;
    int8_t direction_ = 0;
    uint8_t sweeps_ = 0;
    uint16_t steps_ = 0;
    float sweepStartAmps_ = 0;
};

/// Check if homing has exceeded the timeout.
/// homing.cpp line 81
inline bool isHomingTimedOut(uint32_t elapsedMs, uint32_t timeoutMs) {
    return elapsedMs > timeoutMs;
}

/// Check if the measured stroke is too short for safe operation.
/// homing.cpp lines 147-148 (homing::isStrokeTooShort)
inline bool isStrokeTooShortLogic(float measuredStrokeSteps,
                                  float minStrokeLengthMm) {
    return measuredStrokeSteps <= minStrokeLengthMm;
}

}  // namespace homing_logic
