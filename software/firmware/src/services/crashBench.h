// BENCH ONLY, never part of a release or a pull request.
#pragma once

namespace crash_bench {

// `crash ...`, see crashBench.cpp. True if it was one of these.
bool consoleCommand(const char *command);
void consolePoll();

// Around initStepper(), which ends whatever pulses the start before left behind.
void beforeStepper();
void afterStepper();

}  // namespace crash_bench
