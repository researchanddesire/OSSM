#ifndef OSSM_RAMP_TEST_RAMP_TEST_H
#define OSSM_RAMP_TEST_RAMP_TEST_H

// Ramp Test (tuning-test builds, -D OSSM_TUNING_TESTS): runs the Stroke
// Engine's own patterns at a list of values of the servo's internal
// acceleration register (0x03) and records commanded against measured
// position for each. Wired remote only. Procedure and log format:
// docs/ramp-test.md. Logic: lib/OSSMLogic/src/ramp_sweep_logic.h.

namespace ramp_test {

// The menu offers Ramp Test: a tuning-test build with an OSSM HAT.
bool offered();

// rampTest.choose: the program chooser (encoder to pick, press to choose).
void drawChooser();
void choose();

// rampTest.running: start the run; a press skips the current step.
void start();
void skipStep();

}  // namespace ramp_test

#endif  // OSSM_RAMP_TEST_RAMP_TEST_H
