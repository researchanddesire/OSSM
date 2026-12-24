#pragma once

// Bench only, never merged: the longest time each core goes without its idle
// task. That is the time the task watchdog waits for, and it warns after 5 s.
//
//   benchidle reset   starts at zero (the first one also starts the recorder)
//   benchidle         prints RAD_BENCH_IDLE {...}, the figures since then
bool benchIdleCommand(const char *command);
