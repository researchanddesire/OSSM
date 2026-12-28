#pragma once

// Bench only, never merged: a port that takes the test packets of a session and
// throws them away. While it is closed, the network answers every one of them.
//
//   benchport on | off
//   benchport         RAD_BENCH_PORT {...}: how many packets it took since the
//                     start, requests for memory that failed, and the memory now
bool benchPortCommand(const char *command);
