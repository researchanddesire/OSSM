#pragma once

#include "../test_guarded_moves/ossm.h"

namespace ossm {

// Streaming with its real loop (streaming.cpp) on the simulated OSSM. It has
// 100 mm of travel, so a position in percent is also one in millimetres.
class Streaming {
public:
    Streaming();
    // Leaves the mode: the motor stops where it is.
    ~Streaming();
    // stream:<position>:<time>, as an app sends it: 100 is home, 0 all the way
    // out.
    void send(int position, int timeMs);
    // In percent, as PlayControls hands them over from the knob or a remote.
    void speed(double percent);
    void depth(double percent);
    void stroke(double percent);
    void sensation(double percent);
    // For a test that ended early.
    static void leave();
};

// How far out the carriage is. This mode counts down on its way out.
double outMm();

}  // namespace ossm
