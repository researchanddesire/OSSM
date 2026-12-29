// BENCH ONLY, never part of a release or a pull request.
//
// Two words on the USB console, for the rest after a restart:
//   crash   the firmware fails on purpose, as a fault would. Only while the
//           carriage is slow.
//   press   the OSSM's own button goes down for a moment, as under a finger.
//           Only on the page that waits for it.
#pragma once

namespace bench_restart {

bool consoleCommand(const char *command);

// For the task that watches the button.
bool pressed();

}  // namespace bench_restart
