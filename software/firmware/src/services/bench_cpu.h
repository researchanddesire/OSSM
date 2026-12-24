#pragma once

// Bench only, never merged: how long each task runs, and each part of the work
// in the shared timer task.
#include <cstdint>

enum class BenchPart { Watch, Cap, Lead, Force, Guard, Count };

struct BenchPartTime {
    uint32_t cycles, runs, longest;
};
extern BenchPartTime benchParts[static_cast<int>(BenchPart::Count)];

// From the timer task only. An interrupt on the way counts with the part.
class BenchSpan {
public:
    __attribute__((always_inline)) explicit BenchSpan(BenchPart part)
        : time_(benchParts[static_cast<int>(part)]), from_(now()) {}
    __attribute__((always_inline)) ~BenchSpan() {
        const uint32_t took = now() - from_;
        time_.cycles += took;
        ++time_.runs;
        if (took > time_.longest) time_.longest = took;
    }

private:
    __attribute__((always_inline)) static uint32_t now() {
        uint32_t cycles;
        __asm__ __volatile__("rsr.ccount %0" : "=a"(cycles));
        return cycles;
    }
    BenchPartTime &time_;
    const uint32_t from_;
};

// `benchcpu` prints RAD_BENCH_CPU {...}: microseconds since the start, and what
// every task has run until now.
bool benchCpuCommand(const char *command);
