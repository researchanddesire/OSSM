#pragma once
// BENCH ONLY, never part of a release or a pull request: the speed dial of
// Simple Penetration turned to 0 and back at an exact place of a stroke, over
// USB alone, with the mode's code as it is or with its repair.

namespace quick_turn {
// Which of the two the mode's loop runs.
bool repaired();

bool consoleCommand(const char *command);
void consolePoll();
}  // namespace quick_turn
