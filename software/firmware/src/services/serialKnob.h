// BENCH ONLY, never part of a release or a pull request.
#pragma once

namespace serial_knob {

// What the pin of the speed knob would read (0 to 4095), or -1 while nobody
// turns it over USB and the real knob counts.
int raw();
// `knob <0..60>`, `knob alive`, `knob`. True if the command was one of these.
bool consoleCommand(const char *command);
void consolePoll();

}  // namespace serial_knob
