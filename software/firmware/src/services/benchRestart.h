// BENCH ONLY, never part of a release or a pull request.
//
// Three words on the USB console:
//   crash   the firmware fails on purpose, as a fault would. Only while the
//           carriage is slow.
//   press   the OSSM's own button goes down for a moment, as under a finger.
//           Only on the page that waits for it, after a restart.
//   double  the same button twice, quickly: in Streaming, that starts a drawing
//           by hand. It plays one of the bench's own, out of the memory:
//           nothing is stored, and none that the OSSM has is played.
//
// And one line for each start: when its parts began, in milliseconds.
#pragma once

namespace streaming {
struct SavedPattern;
}

namespace bench_restart {

// Machine: the state machine starts, and with it the home, unless the OSSM
// rests. Motor: a home is about to switch the motor on.
enum Part { Machine, Home, Motor, Bluetooth, WiFi, Radios, parts };
void begins(Part part);
void reportStart(bool hat);

bool consoleCommand(const char *command);

// For the task that watches the button.
bool pressed();

// The drawing for the double press that was just asked for here.
bool drawing(streaming::SavedPattern &out);

}  // namespace bench_restart
