#pragma once
// Bench only, never merged: the Force Limit goes off in the middle of a way out of a drawing, but only for the program. The carriage touches
// nothing. Writes down how long it takes until the motor driver gets the first row that knows of it.
#include <cstdint>

bool benchForceLimited(bool real);
bool benchForceYield(bool real);
// A new plan for the hold: `first` is the first row that belongs to it, `accepted` rows are at the driver already.
void benchForcePlanned(uint32_t first, uint32_t accepted);
// The driver has taken the rows from `first` on. `queuedUs` lay before them.
void benchForceRow(uint32_t first, uint32_t rows, uint32_t atUs, uint16_t queuedUs);
// `benchforce 12`: twelve times, one after the other; `benchforce 0`: off; `benchforce`: what has been seen.
bool benchForceCommand(const char *command);
