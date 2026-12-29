#pragma once

// An OSSM's moves in simulated time. The pulse library (FastAccelStepper, the
// version the firmware is built with), services/motorMotion.cpp,
// services/leadLimit.cpp and StrokeEngine.cpp are the real ones; what the motor
// protection allows (services/driveGuard.h) is set by the test.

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
// The acceleration of the move that runs, in mm/s²: it brakes with it, too.
double brake();
// The protection's share of every acceleration, and its speed ceiling in mm/s
// (0 = none), from now on.
void protect(float share, double ceilingMmS = 0);
// How many moves the axis has reported as slower than asked for.
int slowedMoves();
// The motor protection ends the session in `ms`, whatever runs then, as when the
// client that drives is gone (controller_loss.h, then cancelMotorHomingSession):
// what the session asks for no longer counts, and nothing more is planned. The
// pulses planned already, some 10 ms, still go out; on the board the motor's
// outputs are off by then.
void endSessionIn(double ms);
// Warm Up's lead limit in mm/s (0 = the mode's own speed back).
void leadLimit(double mmS);
// Whether Warm Up Mode plays. Then the carriage follows its pulses at no more
// than `carriageMmS`, a body in the way, and is read every 20 ms.
void warmUp(bool plays, double carriageMmS = maxSpeed / stepsPerMm);
// The Force Limit's look at the lead limit, every 5 ms. False if there was
// nothing to do.
bool lookAtLead();
// From now on it looks by itself.
void keepLooking();

// As streaming.cpp hands a point to the axis (planMotion's triangle): on the
// way it never asks for less than it has asked for before.
void streamTo(double mm, double timeMs);

// Stroke Engine's patterns, in the menu's order.
constexpr int patterns = 7;
const char *patternName(int pattern);

// Stroke Engine's strokes between 0 and `mm`: Simple Stroke, or any pattern.
class Strokes {
public:
    Strokes(double mm, double speedPercent, int pattern = 0);
    ~Strokes();
    // What the play loop does when one of these has changed.
    void depth(double mm);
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
