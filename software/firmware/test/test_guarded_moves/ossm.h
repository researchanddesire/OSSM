#pragma once

// An OSSM's moves in simulated time. The pulse library (FastAccelStepper, the
// version the firmware is built with), services/motorMotion.cpp,
// services/leadLimit.cpp and StrokeEngine.cpp are the real ones; what the motor
// protection allows (services/driveGuard.h) is set by the test.

#include <cstdint>

#include "MotionAxis.h"
#include "stroke_points_logic.h"

namespace ossm {

constexpr double stepsPerMm = 20;
constexpr double maxSpeed = 1000 * stepsPerMm;           // Config::Driver
constexpr double maxAcceleration = 50000 * stepsPerMm;

// A fresh OSSM that stands at 0.
MotionAxis &begin();
void runMs(double ms);
// Where the pulses that really went out have taken the carriage.
double carriageMm();
// The protection's share of every acceleration, and its speed ceiling in mm/s
// (0 = none), from now on.
void protect(float share, double ceilingMmS = 0);
// How many moves the axis has reported as slower than asked for.
int slowedMoves();
// Warm Up's lead limit in mm/s (0 = the mode's own speed back).
void leadLimit(double mmS);
// Whether Warm Up Mode plays. Then the carriage follows its pulses at no more
// than `carriageMmS`, a body in the way, and is read every 20 ms.
void warmUp(bool plays, double carriageMmS = maxSpeed / stepsPerMm);
// The Force Limit's look at the lead limit, every 5 ms. False if there was
// nothing to do.
bool lookAtLead();

// As streaming.cpp hands a point to the axis (planMotion's triangle): on the
// way it never asks for less than it has asked for before.
void streamTo(double mm, double timeMs);

// The rail that Strokes plays on and what Stroke Engine keeps free at its ends.
constexpr float railMm = 200;
constexpr float keepoutMm = 6;
// Stroke Engine's patterns, in the menu's order.
constexpr int patterns = 7;
const char *patternName(int pattern);

// Stroke Engine's Simple Stroke between 0 and `mm`, or any pattern in a travel.
class Strokes {
public:
    Strokes(double mm, double speedPercent);
    Strokes(int pattern, float sensation, stroke_points::Span travel, double speedPercent);
    ~Strokes();
    // What the play loop does while the nearest and the deepest point are
    // used: the travel goes one step towards the wanted one. Gives the travel
    // that the next stroke is planned with.
    stroke_points::Span follow(stroke_points::Span wanted);
    // What the play loop does ten times a second while a remote owns the speed.
    void remoteSpeed(double speedPercent);

private:
    stroke_points::Glide glide_;
};

}  // namespace ossm
