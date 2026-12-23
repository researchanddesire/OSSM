#pragma once
// BENCH ONLY, never part of a release or a pull request. Tells where every
// stroke ends (the command and the carriage) against what was asked for, and
// pretends a peak of the supply when the command passes a place on the way
// out. For a comparison, one such stroke can run with the brake's rule of
// before the repair.
#include <cstdint>

namespace bench_brake {
// This stroke runs with the rule of before the repair.
bool oldRule();
// From the motion axis: a mode asked for this target.
void asked(int32_t target);

bool consoleCommand(const char *command);
void consolePoll();
}  // namespace bench_brake
