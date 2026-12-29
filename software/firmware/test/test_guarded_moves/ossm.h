#pragma once

// An OSSM's moves in simulated time. The pulse library (FastAccelStepper, the
// version the firmware is built with), services/motorMotion.cpp and
// StrokeEngine.cpp are the real ones.

#include <cstdint>
#include <vector>

#include "MotionAxis.h"

namespace ossm {

constexpr double stepsPerMm = 20;
constexpr double maxSpeed = 1000 * stepsPerMm;           // Config::Driver
constexpr double maxAcceleration = 50000 * stepsPerMm;

// A fresh OSSM that stands at 0.
MotionAxis &begin();
void runMs(double ms);
// Where the pulses that really went out have taken the carriage.
double carriageMm();
// The brake of the move that runs, in mm/s2.
double brake();
// Stroke Engine's strokes between 0 and `mm`: Simple Stroke.
class Strokes {
public:
    Strokes(double mm, double speedPercent);
    ~Strokes();
    // What the play loop does when it has changed.
    void stroke(double mm);
    // A body holds the carriage at `mm`, and the Force Limit has it stay there
    // at the motor's cap. More than the rail: it gives way.
    void body(double mm);
    // What the play loop does at Speed 0, and how many ms that takes: it goes
    // on when the carriage stands. Then the first speed after that.
    double stop();
    void start(double speedPercent);
    // The strokes and the play loop run at the same time, so a stop can come
    // between any two calls that the strokes make to the axis or to a lock.
    // Counted from now on, these are the points of all the turns, from one
    // sleep to the next, in which the strokes change the move within `ms`.
    std::vector<int> pointsOfChanges(double ms);
    // Halts the strokes at one of them, until they next have the turn.
    void haltAt(int point);
    // Speed 0, and at this point of its own (1, 2...) the halted strokes go on
    // until they sleep. `strokesFirst` says whether they were halted until then.
    double stop(int point, bool &strokesFirst);
    // What the play loop does ten times a second while a remote owns the speed.
    void remoteSpeed(double speedPercent);
};

}  // namespace ossm
