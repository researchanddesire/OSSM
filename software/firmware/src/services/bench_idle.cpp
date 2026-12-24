#include "bench_idle.h"

#include <Arduino.h>
#include <cstring>
#include <esp_freertos_hooks.h>
#include <esp_timer.h>

namespace {
constexpr uint32_t kOverMs[] = {10, 50, 100, 250, 500, 1000, 2500};
constexpr size_t kOvers = sizeof(kOverMs) / sizeof(kOverMs[0]);

struct Core {
    portMUX_TYPE lock;
    int64_t since, last;     // us since the start of the firmware
    int64_t longestEnd;      // when the longest time ended
    uint64_t asleep;         // cycles in which the processor waited for an interrupt
    uint32_t longest, turns; // us, and how often the idle task came round
    uint32_t over[kOvers];
    uint32_t counter;        // the processor's own counter, as last read
    bool counting;
};
DRAM_ATTR Core cores[portNUM_PROCESSORS] = {{portMUX_INITIALIZER_UNLOCKED}, {portMUX_INITIALIZER_UNLOCKED}};
bool started;

// The first performance counter of each core counts the cycles it waits for an
// interrupt (selector 6, mask 0x100). Each core reaches only its own counters.
constexpr uint32_t kPerfEnable = 0x101000, kPerfValue0 = 0x101080, kPerfControl0 = 0x101100;
__attribute__((always_inline)) inline uint32_t readPerf(uint32_t address) {
    uint32_t value;
    __asm__ __volatile__("rer %0, %1" : "=a"(value) : "a"(address));
    return value;
}
__attribute__((always_inline)) inline void writePerf(uint32_t address, uint32_t value) {
    __asm__ __volatile__("wer %0, %1\n memw" : : "a"(value), "a"(address));
}

IRAM_ATTR void clear(Core &core, int64_t now) {
    core.since = core.last = core.longestEnd = now;
    core.asleep = 0;
    core.longest = core.turns = 0;
    for (size_t i = 0; i < kOvers; ++i) core.over[i] = 0;
}

// Runs in the idle task of each core, right beside the watchdog's own function.
IRAM_ATTR bool idleTurn() {
    Core &core = cores[xPortGetCoreID()];
    portENTER_CRITICAL(&core.lock);
    const int64_t now = esp_timer_get_time();
    const uint32_t gap = static_cast<uint32_t>(now - core.last);
    core.last = now;
    ++core.turns;
    if (gap > core.longest) {
        core.longest = gap;
        core.longestEnd = now;
    }
    if (gap >= 1000 * kOverMs[0])
        for (size_t i = 0; i < kOvers; ++i) core.over[i] += gap >= 1000 * kOverMs[i];
    if (!core.counting && &core == &cores[0]) {
        core.counting = true;
        writePerf(kPerfControl0, (6u << 8) | (0x100u << 16));
        writePerf(kPerfValue0, 0);
        writePerf(kPerfEnable, 1);
        core.counter = 0;
    }
    const uint32_t counter = core.counting ? readPerf(kPerfValue0) : 0;
    core.asleep += counter - core.counter;
    core.counter = counter;
    portEXIT_CRITICAL(&core.lock);
    return true;  // the core may sleep until the next interrupt
}

void reset() {
    if (!started) {
        started = true;
        const int64_t now = esp_timer_get_time();
        for (auto &core : cores) clear(core, now);
        for (int i = 0; i < portNUM_PROCESSORS; ++i)
            ESP_ERROR_CHECK(esp_register_freertos_idle_hook_for_cpu(idleTurn, i));
        return;
    }
    for (auto &core : cores) {
        portENTER_CRITICAL(&core.lock);
        clear(core, esp_timer_get_time());
        portEXIT_CRITICAL(&core.lock);
    }
}

void print(const char *what) {
    static char line[640];
    const int64_t at = esp_timer_get_time();
    int used = snprintf(line, sizeof line, "\nRAD_BENCH_IDLE {\"what\":\"%s\",\"us\":%lld,\"mhz\":%lu,\"over_ms\":[", what,
                        static_cast<long long>(at), static_cast<unsigned long>(getCpuFrequencyMhz()));
    for (size_t i = 0; i < kOvers; ++i)
        used += snprintf(line + used, sizeof line - used, "%s%lu", i ? "," : "", static_cast<unsigned long>(kOverMs[i]));
    used += snprintf(line + used, sizeof line - used, "],\"cores\":[");
    for (int i = 0; i < portNUM_PROCESSORS; ++i) {
        portENTER_CRITICAL(&cores[i].lock);
        Core core = cores[i];
        const int64_t now = esp_timer_get_time();
        portEXIT_CRITICAL(&cores[i].lock);
        const uint32_t open = started ? static_cast<uint32_t>(now - core.last) : 0;
        if (open > core.longest) core.longest = open, core.longestEnd = now;  // the time still running counts too
        used += snprintf(line + used, sizeof line - used,
                         "%s{\"since_us\":%lld,\"for_us\":%lld,\"longest_us\":%lu,\"longest_end_us\":%lld,\"open_us\":%lu,"
                         "\"turns\":%lu,\"asleep_us\":%llu,\"over\":[",
                         i ? "," : "", static_cast<long long>(core.since), static_cast<long long>(now - core.since),
                         static_cast<unsigned long>(core.longest), static_cast<long long>(core.longestEnd),
                         static_cast<unsigned long>(open), static_cast<unsigned long>(core.turns),
                         static_cast<unsigned long long>(core.asleep / getCpuFrequencyMhz()));
        for (size_t k = 0; k < kOvers; ++k)
            used += snprintf(line + used, sizeof line - used, "%s%lu", k ? "," : "", static_cast<unsigned long>(core.over[k]));
        used += snprintf(line + used, sizeof line - used, "]}");
    }
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
}
}  // namespace

bool benchIdleCommand(const char *command) {
    if (strcmp(command, "benchidle reset") == 0) {
        reset();
        print("reset");
        return true;
    }
    if (strcmp(command, "benchidle") != 0) return false;
    print(started ? "since" : "off");
    return true;
}
