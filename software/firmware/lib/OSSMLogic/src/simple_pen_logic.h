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

/// Whether a stroke on its way takes the speed that is set now: when it differs
/// by more than a tenth from the one the stroke has. Less than that waits for
/// the next stroke, so the noise of the speed knob plans no stroke anew. So do
/// the last 30 ms: their pulses are planned already, and a hard brake that is
/// planned anew there ends some steps too late.
/// `strokeSpeed` is 0 until a session has started its first stroke.
inline bool strokeTakesSpeed(float strokeSpeed, float speed, int32_t stepsLeft) {
    return std::abs(stepsLeft) > strokeSpeed * 0.03f && strokeSpeed > 0 &&
           std::abs(speed - strokeSpeed) > strokeSpeed / 10;
}

/// After Speed 0: whether the stroke has to wait before it goes on, because the
/// carriage is still braking. A stop takes 1 / speedPercent seconds
/// (calculateSpeed / calculateAcceleration), so below 10 % it lasts longer than
/// the loop's 100 ms pause. A new target would replace its brake with that of
/// the speed now set, which is far softer near 1 %, and the carriage would run
/// up to 31 mm past the end of its stroke.
inline bool stopStillRuns(bool stopped, bool moving) {
    return stopped && moving;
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

/// Calculate distance traveled in one stroke, in meters.
/// simple_penetration.cpp lines 97-100
inline double calculateStrokeDistance(float strokePercent,
                                     float measuredStrokeSteps,
                                     float stepsPerMm) {
    return ((strokePercent / 100.0f) * measuredStrokeSteps / stepsPerMm) /
           1000.0;
}

}  // namespace simple_pen_logic
