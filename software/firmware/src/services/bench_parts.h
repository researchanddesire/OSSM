#pragma once

#include <cstdint>

#include "drawn_pulse_queue.h"

// Bench only, never merged: where the drawing's task spends its time. Each mark
// says what begins now; the time since the last mark goes to what began there.
// A higher task or an interrupt on the way counts with the part.
enum class BenchPart : uint8_t {
    Checks,      // which mode is open
    Guard,       // may the motor move
    Enter,       // into the turn, with its lock
    Read,        // settings and the state of the motor
    Limits,      // has a setting changed
    Front,       // the next row that is ready
    Successors,  // the rows behind it
    Gate,        // to the motor driver and back, with its lock
    Write,       // the rows go to the driver
    After,       // what the driver took is written down
    Leave,       // out of the turn
    Limit,       // what the Force Limit says
    Hold,        // must the drawing wait for the carriage
    Rest,
    Asleep,      // the task waits, everything else on this core runs
    Count
};
void benchMark(BenchPart next);
// `benchparts reset`, and `benchparts` for one RAD_BENCH_PARTS line per pair of counters.
bool benchPartsCommand(const char *command);
void benchPartsPoll();
// After a turn in which the motor driver had no room for another row, the task
// waits two milliseconds with `benchpace 2`, and with `benchpace 3` only if the
// refused row was too long by more than one. `benchpace 1` is what the firmware
// does today, and `benchpace 4` is the proposed change itself, feederSleepMs().
extern volatile uint8_t benchPace;
extern volatile bool benchDriverFull;
inline unsigned benchWaitMs() {
    if (!benchDriverFull || benchPace == 1) return 1;
    return benchPace == 2 || drawn_pattern::benchRoomUs > 1000 ? 2 : 1;
}
