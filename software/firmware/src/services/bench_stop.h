#pragma once
// Bench only, never merged. Shows on a machine that a Stop right after a new
// target holds: the stop as staging has it and the repaired one in one image, a
// stop that comes about 1 ms after a target, and a record of every stop.
#include <cstdint>

class FastAccelStepper;

namespace bench_stop {
extern volatile bool today;           // `benchstop today`: stops as staging does
extern volatile int32_t offsetSteps;  // `benchstop offset 80`: Simple Penetration plays that many mm further out
void begin(FastAccelStepper *pulse);
bool command(const char *line);       // one line from the USB console
void commandCame();                   // go:menu arrived over Bluetooth
void targetGiven(int32_t target, bool fresh);  // by a mode; fresh: a new one while pulses run
void stopBegins();                    // the command lock is in hand
void stopHolds();                     // and goes back next
void stopReturned();                  // it is back
// The way of one Speed 0 from Bluetooth to the pulse library: 0 it arrived, 1 read from
// the queue, 2 taken over by the screen's task, 3 seen by Stroke Engine's loop, 4 the
// brake is given to the pulse library, 5 the pulses have ended. `benchstop delay` tells.
void speedCame(bool zero);
void moment(int which);
}  // namespace bench_stop
