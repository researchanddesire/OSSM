#pragma once

#include "../test_guarded_moves/ossm.h"

namespace ossm {

// Simple Penetration with its real loop (simple_penetration.cpp) on the
// simulated OSSM. It plays between 0 and `strokeMm`, and stands still until it
// gets a speed.
class SimplePenetration {
public:
    explicit SimplePenetration(double strokeMm);
    // Opened again without a homing run, with the carriage where it stands, and
    // with a speed that is already up in the loop's first pass.
    SimplePenetration(double strokeMm, double percent);
    // Leaves the mode: the motor stops where it is.
    ~SimplePenetration();
    // In percent, as PlayControls hands it over from the knob or a remote.
    void speed(double percent);
    void stroke(double percent);
    int strokes() const;
    // The force limit ends the running stroke here. The carriage waits until the
    // stroke would have been back, or goes back at once.
    void press(bool waits = true);
    // A Stop inside the loop's next pass, after that asked whether it may go on.
    void stopInNextPass();

private:
    void play(double strokeMm, double percent);
};

// How far out the carriage is. This mode counts down on its way out.
double outMm();

}  // namespace ossm
