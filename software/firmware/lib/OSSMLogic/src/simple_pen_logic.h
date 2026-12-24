#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// Pure logic extracted from src/ossm/simple_penetration/simple_penetration.cpp.
// No hardware dependencies — testable on native platform.

namespace simple_pen_logic {

/// Calculate stepper speed in steps/s from a speed percentage.
/// simple_penetration.cpp lines 33-34
inline float calculateSpeed(float speedPercent, float maxSpeedMmPerSec,
                             float stepsPerMm) {
    return stepsPerMm * maxSpeedMmPerSec * speedPercent / 100.0f;
}

/// Calculate stepper acceleration in steps/s^2 from a speed percentage.
/// Acceleration scales quadratically with speed (speed^2).
/// simple_penetration.cpp lines 35-37
inline float calculateAcceleration(float speedPercent, float maxSpeedMmPerSec,
                                   float accelerationScaling,
                                   float stepsPerMm) {
    return stepsPerMm * maxSpeedMmPerSec * speedPercent * speedPercent /
           accelerationScaling;
}

/// Check if the speed knob is in the dead zone (effectively zero).
/// simple_penetration.cpp lines 39-40
inline bool isInDeadZone(float knobValue, float deadZonePercentage) {
    return knobValue < deadZonePercentage;
}

/// Calculate the target position for the next stroke.
/// simple_penetration.cpp lines 77-82
inline int32_t calculateTarget(bool isForward, float strokePercent,
                                float measuredStrokeSteps) {
    if (isForward) {
        return -std::abs((strokePercent / 100.0f) * measuredStrokeSteps);
    }
    return 0;
}

/// Where the stroke that is on its way ends. A smaller Stroke counts at once,
/// a larger one from the next stroke.
inline int32_t targetOnTheWay(int32_t target, bool isForward,
                              float strokePercent, float measuredStrokeSteps) {
    if (!isForward) return target;
    return std::max(target, calculateTarget(true, strokePercent, measuredStrokeSteps));
}

/// Whether the stroke is over. On the way out its end may have moved behind
/// the carriage: then it turns around where it is.
inline bool isStrokeOver(int32_t stepsLeft, bool isForward) {
    return stepsLeft == 0 || (isForward && stepsLeft > 0);
}

/// Whether the stroke waits before it goes on after a stop. A stop takes
/// 1 / speedPercent seconds (calculateSpeed / calculateAcceleration), and a new
/// target would replace its brake.
inline bool stopStillRuns(bool stopped, bool moving) {
    return stopped && moving;
}

/// Calculate distance traveled in one stroke, in meters.
/// simple_penetration.cpp lines 97-100
inline double calculateStrokeDistance(float strokePercent,
                                     float measuredStrokeSteps,
                                     float stepsPerMm) {
    return ((strokePercent / 100.0f) * measuredStrokeSteps / stepsPerMm) /
           1000.0;
}

}  // namespace simple_pen_logic
