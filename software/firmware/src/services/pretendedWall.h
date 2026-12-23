#pragma once
// BENCH ONLY, never part of a release or a pull request: a pretended wall for
// drawings (pretended_wall_logic.h), a fence around them (bench_fence_logic.h)
// and a drawing played over USB alone.
#include <cstdint>

namespace pretended_wall {
// From the Force Limit's timer, for every look at the newest reading: `mm` is
// where the carriage is and becomes where it is said to be, `commandMm` where
// the pulses have sent it. True while the program is to believe that the
// servo's own cap is in control.
bool reading(uint32_t nowMs, bool valid, uint32_t sequence, bool drawingFrame, float commandMm, float &mm);
// The current is said to be past the ceiling.
bool overCeiling();

bool consoleCommand(const char *command);
void consolePoll();
}  // namespace pretended_wall
