#pragma once

#include "../test_guarded_moves/ossm.h"

namespace ossm {

// Simple Penetration with its real loop (simple_penetration.cpp) on the
// simulated OSSM. It plays between 0 and `strokeMm`, and stands still until it
// gets a speed.
class SimplePenetration {
public:
    explicit SimplePenetration(double strokeMm);
    ~SimplePenetration();
    // In percent, as PlayControls hands it over from the knob or a remote.
    void speed(double percent);
    int strokes() const;
    // The force limit ends the running stroke here, and the carriage waits until
    // the stroke would have been back.
    void press();
    // A Stop inside the loop's next pass, after that asked whether it may go on.
    void stopInNextPass();
};

// How far out the carriage is. This mode counts down on its way out.
double outMm();

}  // namespace ossm
