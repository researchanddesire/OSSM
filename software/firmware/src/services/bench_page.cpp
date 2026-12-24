#include "bench_page.h"

#include <Arduino.h>
#include <cstring>
#include <esp_timer.h>

namespace {
constexpr uint32_t kOverMs[] = {10, 50, 100, 250, 500, 1000, 2500};
constexpr size_t kOvers = sizeof(kOverMs) / sizeof(kOverMs[0]);

struct Page {
    int64_t since, last, longestEnd;  // us since the start of the firmware
    uint32_t rounds, longest;
    uint32_t over[kOvers];
};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Page page;

void count(Page &p, int64_t now) {
    const uint32_t gap = static_cast<uint32_t>(now - p.last);
    if (gap > p.longest) {
        p.longest = gap;
        p.longestEnd = now;
    }
    for (size_t i = 0; i < kOvers; ++i) p.over[i] += gap >= 1000 * kOverMs[i];
}
}  // namespace

void benchPageRound() {
    portENTER_CRITICAL(&lock);
    const int64_t now = esp_timer_get_time();
    count(page, now);
    page.last = now;
    ++page.rounds;
    portEXIT_CRITICAL(&lock);
}

bool benchPageCommand(const char *command) {
    const bool reset = strcmp(command, "benchpage reset") == 0;
    if (!reset && strcmp(command, "benchpage") != 0) return false;
    portENTER_CRITICAL(&lock);
    const int64_t now = esp_timer_get_time();
    if (reset) {
        page = {};
        page.since = page.last = page.longestEnd = now;
    }
    Page p = page;
    portEXIT_CRITICAL(&lock);
    if (!reset) count(p, now);  // the round still running counts too
    static char line[300];
    int used = snprintf(line, sizeof line,
                        "\nRAD_BENCH_PAGE {\"what\":\"%s\",\"for_us\":%lld,\"rounds\":%lu,\"longest_us\":%lu,\"longest_end_us\":%lld,\"over\":[",
                        reset ? "reset" : "since", static_cast<long long>(now - p.since), static_cast<unsigned long>(p.rounds),
                        static_cast<unsigned long>(p.longest), static_cast<long long>(p.longestEnd - p.since));
    for (size_t i = 0; i < kOvers; ++i)
        used += snprintf(line + used, sizeof line - used, "%s%lu", i ? "," : "", static_cast<unsigned long>(p.over[i]));
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
    return true;
}
