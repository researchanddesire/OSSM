#pragma once

// Drive Tuning Lab: bench tests of the 57AIM30 servo's loop settings, run
// from the wired remote on a machine with an OSSM HAT, offered only on
// development builds (OSSM_DRIVE_LAB, `pio run -e development`). Each test writes
// the drive's RAM through services/driveTuning.h and puts the drive's own
// values back when it ends; leaving the lab (long press), an error and a
// restart do too. Results are shown on the screen and printed on the serial
// console as `DRIVELAB,...` CSV lines (docs/drive-tuning-lab.md).
//
// Controls: turn the encoder to choose, press to start or go on, double
// press to go back, long press to stop everything and leave.
namespace drive_lab {

// State-machine action on entering the lab: starts the lab's task.
void start();
// A short press of the encoder button in the lab.
void press();
// A double press: back one page.
void back();
// Serial `livetune ...` (docs/drive-tuning-lab.md, "Live tune"): true when
// the command was this module's. Development builds only.
bool consoleCommand(const char *command);

}  // namespace drive_lab
