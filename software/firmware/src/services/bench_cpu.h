#pragma once

// Bench only, never merged. `benchcpu` prints RAD_BENCH_CPU {...}: microseconds
// since the start, and how long every task has run until now.
bool benchCpuCommand(const char *command);
