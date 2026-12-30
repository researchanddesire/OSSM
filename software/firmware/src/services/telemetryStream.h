#pragma once

// Live telemetry for Teleplot over the USB serial port (docs/teleplot.md).
// Development builds (or -D OSSM_TELEPLOT) only. Off at every boot. `plot` turns it on at 50 ms, `plot <ms>` at 30-1000 ms,
// `plot off` turns it off. Read-only: it prints what the HAT reader, the
// Force Limit and the stepper already publish and adds no RS-485 traffic.
namespace telemetryStream {

// From the serial console: true when the line was a `plot` command.
bool command(const char *line);

// From the serial console's loop (every 20 ms) while busy(). Prints one
// sample when due.
void poll();

// True while `plot` is on.
bool busy();

}  // namespace telemetryStream
