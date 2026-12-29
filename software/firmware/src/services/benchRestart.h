// BENCH ONLY, never part of a release or a pull request.
//
// Two words on the USB console, for the rest after a restart:
//   crash   the firmware fails on purpose, as a fault would. Only while the
//           carriage is slow.
//   press   the OSSM's own button goes down for a moment, as under a finger.
//           Only on the page that waits for it.
//
// And one line for each start: when its parts began, in milliseconds.
#pragma once

namespace bench_restart {

// Machine: the state machine starts, and with it the home, unless the OSSM
// rests. Motor: a home is about to switch the motor on.
enum Part { Machine, Home, Motor, Bluetooth, WiFi, Radios, parts };
void begins(Part part);
void reportStart(bool hat);

bool consoleCommand(const char *command);

// For the task that watches the button.
bool pressed();

}  // namespace bench_restart
