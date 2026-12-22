#pragma once

// Development builds only: press the rear end stop at standstill at chosen
// output caps (0x18) and log what the drive reports, to tell whether 0x0F is
// the supply current or the winding current (docs/force-reading.md, "Stall
// test"). At a stall the winding current rises in step with the cap and the
// supply current with its square.
//
// `stalltest [cap%,cap%,...] [holdMs]` (default 20,40,60 and 2000 ms, hold
// at most 2500 ms: the drive halves its output after 3 s of stall),
// `stalltest stop`. Runs only from the menu with the machine homed, an OSSM
// HAT as the bus's only master and the drive on STEP/DIR. 0x18 is written
// through the drive settings layer (RAM only, read back, put back at the
// end, on any Stop and before homing) and only with the carriage off the
// stop. On other builds the command does nothing.
namespace stall_test {

// True when the command was `stalltest ...`.
bool consoleCommand(const char *command);

}  // namespace stall_test
