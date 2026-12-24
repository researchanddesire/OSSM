#pragma once

// Development builds only: a read-only scan of the 57AIM30's undocumented
// registers (0x1A and up), to look for one that reports the motor's own
// winding or phase current (docs/force-reading.md, "Register scan"). Every
// read goes through the HAT reader (requestOssmHatRegisterRead), one read in
// place of one telemetry read, only on a bus this board owns. Nothing is
// ever written. On other builds both calls do nothing.
namespace registerScan {

// `regscan [start [end]]` (default 0x1A to 0xFF), `regwatch <start> [count]`,
// `regwatch off`. True when the command was one of these.
bool consoleCommand(const char *command);
// From the console task, every pass while consoleBusy().
void consolePoll();
// True while a scan runs or a register is watched.
bool consoleBusy();

}  // namespace registerScan
