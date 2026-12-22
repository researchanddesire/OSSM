#pragma once

// Heap diagnostics for the `staging-heapdiag` build only (-D OSSM_HEAP_DIAG).
// Every other build compiles none of it. Commands arrive through the serial
// console (services/serialIdentity.cpp); output lines start with RAD_H and are
// read by software/scripts/heapdiag/heapdiag.py.
#if defined(OSSM_HEAP_DIAG) && defined(ARDUINO) && !defined(PIO_UNIT_TESTING)
#define OSSM_HEAP_DIAG_ACTIVE 1

// First thing in setup(): failed-allocation hook, trace buffer, a trace from
// boot if the previous boot asked for one.
void heapDiagStart();
// A console command; true when it was one of ours.
bool heapDiagCommand(const char *command);
// Every pass of the console loop (20 ms): lowest-point snapshots and the
// once-a-second timeline.
void heapDiagPoll();
#endif
