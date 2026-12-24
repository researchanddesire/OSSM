#include "bench_parts.h"

#include <Arduino.h>
#include <cstring>
#include <esp_timer.h>

namespace {
constexpr size_t kParts = static_cast<size_t>(BenchPart::Count);
// Two of the processor's own counters at a time, one pair after the other.
struct Pair {
    const char *names;
    uint32_t control0, control1;
};
constexpr uint32_t control(uint32_t select, uint32_t mask, bool inInterrupts = false) {
    return select << 8 | mask << 16 | (inInterrupts ? 1u << 3 : 0);
}
constexpr Pair kPairs[] = {
    {"\"instructions\",\"waits_for_code\"", control(2, 0x8DFF), control(4, 0x01FF)},
    {"\"waits_for_data\",\"in_interrupts\"", control(3, 0x01FE), control(0, 0x0001, true)},
    {"\"bubbles\",\"replays\"", control(6, 0x00FD), control(5, 0x01FF)},
    {"\"code_busy\",\"code_miss\"", control(4, 0x0002), control(4, 0x0001)},
};
constexpr size_t kPairCount = sizeof(kPairs) / sizeof(kPairs[0]);
constexpr uint32_t kTurnsEach = 1000;  // about a second, then the next pair

struct Sum {
    uint64_t cycles, first, second;
    uint32_t times, longest;
};
struct State {
    uint32_t cycles, first, second;  // as last read
    uint32_t turns;                  // with this pair
    uint8_t running, pair;
    bool counting;
    Sum sums[kPairCount][kParts];
};
DRAM_ATTR State state;
DRAM_ATTR uint32_t controls[kPairCount][2];
enum class Ask : uint8_t { None, Clear, Copy, Ready };
DRAM_ATTR volatile Ask ask = Ask::None;
Sum (*copy)[kParts];
size_t printed = kPairCount;

constexpr uint32_t kEnable = 0x101000, kValue = 0x101080, kControl = 0x101100;
#define READ_PERF(address, value) __asm__ __volatile__("rer %0, %1" : "=a"(value) : "a"(address))
#define WRITE_PERF(address, value) __asm__ __volatile__("wer %0, %1\n memw" : : "a"(value), "a"(address))
#define READ_CYCLES(value) __asm__ __volatile__("rsr.ccount %0" : "=a"(value))

IRAM_ATTR __attribute__((noinline)) void between() {
    // Runs once a turn, while the task is about to wait.
    if (ask == Ask::Clear) {
        uint32_t *word = reinterpret_cast<uint32_t *>(state.sums);
        for (size_t i = 0; i < sizeof state.sums / 4; ++i) word[i] = 0;
        state.counting = false;
        ask = Ask::None;
    } else if (ask == Ask::Copy) {
        const uint32_t *from = reinterpret_cast<const uint32_t *>(state.sums);
        uint32_t *to = reinterpret_cast<uint32_t *>(copy);
        for (size_t i = 0; i < sizeof state.sums / 4; ++i) to[i] = from[i];
        ask = Ask::Ready;
    }
    if (!controls[0][0]) return;  // nobody has asked yet
    if (!state.counting || ++state.turns >= kTurnsEach) {
        state.pair = state.counting ? (state.pair + 1) % kPairCount : 0;
        state.turns = 0;
        state.counting = true;
        WRITE_PERF(kControl, controls[state.pair][0]);
        WRITE_PERF(kControl + 4, controls[state.pair][1]);
        WRITE_PERF(kEnable, 1);
    }
}
}  // namespace

IRAM_ATTR __attribute__((noinline)) void benchMark(BenchPart next) {
    uint32_t cycles, first, second;
    READ_CYCLES(cycles);
    READ_PERF(kValue, first);
    READ_PERF(kValue + 4, second);
    if (state.counting) {
        Sum &sum = state.sums[state.pair][state.running];
        const uint32_t took = cycles - state.cycles;
        sum.cycles += took;
        sum.first += first - state.first;
        sum.second += second - state.second;
        ++sum.times;
        if (took > sum.longest) sum.longest = took;
    }
    state.running = static_cast<uint8_t>(next);
    if (next == BenchPart::Asleep) between();
    READ_PERF(kValue, state.first);
    READ_PERF(kValue + 4, state.second);
    READ_CYCLES(state.cycles);
}

volatile uint8_t benchPace = 1;
volatile bool benchDriverFull = false;

bool benchPartsCommand(const char *command) {
    if (strncmp(command, "benchpace ", 10) == 0 && command[10] >= '1' && command[10] <= '4' && !command[11]) {
        benchPace = command[10] - '0';
        Serial.printf("\nRAD_BENCH_PARTS {\"what\":\"pace\",\"pace\":%u}\n", static_cast<unsigned>(benchPace));
        return true;
    }
    if (strcmp(command, "benchparts reset") == 0) {
        for (size_t i = 0; i < kPairCount; ++i) {
            controls[i][0] = kPairs[i].control0;
            controls[i][1] = kPairs[i].control1;
        }
        ask = Ask::Clear;
        Serial.printf("\nRAD_BENCH_PARTS {\"what\":\"reset\"}\n");
        return true;
    }
    if (strcmp(command, "benchparts") != 0) return false;
    if (copy) return true;  // still printing
    copy = static_cast<Sum(*)[kParts]>(malloc(sizeof state.sums));
    if (!copy) {
        Serial.printf("\nRAD_BENCH_PARTS {\"what\":\"no memory\"}\n");
        return true;
    }
    printed = 0;
    ask = Ask::Copy;
    return true;
}

// One line at a time: the console's own work goes on in between.
void benchPartsPoll() {
    if (!copy || ask != Ask::Ready) return;
    static char line[1100];
    const size_t p = printed;
    int used = snprintf(line, sizeof line, "\nRAD_BENCH_PARTS {\"what\":\"pair\",\"pair\":%u,\"counters\":[%s],\"mhz\":%lu,\"parts\":[",
                        static_cast<unsigned>(p), kPairs[p].names, static_cast<unsigned long>(getCpuFrequencyMhz()));
    for (size_t i = 0; i < kParts; ++i) {
        const Sum &sum = copy[p][i];
        used += snprintf(line + used, sizeof line - used, "%s[%llu,%llu,%llu,%lu,%lu]", i ? "," : "",
                         static_cast<unsigned long long>(sum.cycles), static_cast<unsigned long long>(sum.first),
                         static_cast<unsigned long long>(sum.second), static_cast<unsigned long>(sum.times),
                         static_cast<unsigned long>(sum.longest));
    }
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
    if (++printed < kPairCount) return;
    ask = Ask::None;
    free(copy);
    copy = nullptr;
}
