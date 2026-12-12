#ifndef OSSM_STATE_CALIBRATION_H
#define OSSM_STATE_CALIBRATION_H

#include <Arduino.h>

/**
 * Calibration state - tracks homing and calibration data
 * This state persists across sessions until device is re-homed
 */
struct CalibrationState {
    float currentSensorOffset = 0;
    float measuredStrokeSteps = 0;
    bool isHomed = false;
    bool isForward = true;  // Homing direction
    // True for exactly one StrokeEngine entry immediately after a physical
    // home; consumed (cleared) by startStrokeEngineTask. Gates whether the
    // StrokeEngine origin may be (re-)adopted from the current position.
    bool justHomed = false;
};

extern CalibrationState calibration;

// Every place that drops the home names why: a warning and a
// "HOME,dropped,why=..." serial line. Call it outside critical sections,
// only when the home was held before (wasHomed) and is gone now.
void logHomeDropped(const char *why);

// Logs once, on scope exit, if the home was held on entry and is gone:
// for functions that drop it inside a critical section.
struct HomeDropLog {
    explicit HomeDropLog(const char *why) : why_(why), wasHomed_(calibration.isHomed) {}
    ~HomeDropLog() {
        if (wasHomed_ && !calibration.isHomed) logHomeDropped(why_);
    }
    HomeDropLog(const HomeDropLog &) = delete;
    HomeDropLog &operator=(const HomeDropLog &) = delete;

private:
    const char *why_;
    bool wasHomed_;
};

#endif  // OSSM_STATE_CALIBRATION_H
