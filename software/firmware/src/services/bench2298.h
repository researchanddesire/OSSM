#pragma once
// Bench only, never part of a release: provoked stops (rad-app#2855) and gaps
// in the step queue (rad-app#3425).
#include <cstdint>
namespace bench2298 {
void begin();                     // after initStepper(), on the stepper's core
bool deaf();                      // the HAT reader throws away what it hears
bool driveTaken();                // register 0 is taken to read 1
void stopRequested();             // the axis was asked to brake
bool command(const char *line);   // one line from the USB console
}
