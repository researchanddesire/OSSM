#include "bench_page.h"

#include <Arduino.h>
#include <cstdlib>
#include <cstring>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace driveGuard {
void benchHeat(int celsius, int percent);  // added to driveGuard.cpp for the bench
}

namespace {
constexpr uint32_t kOverMs[] = {10, 50, 100, 250, 500, 1000, 2500};
constexpr size_t kOvers = sizeof(kOverMs) / sizeof(kOverMs[0]);

struct Page {
    int64_t since, last, longestEnd;  // us since the start of the firmware
    uint32_t rounds, longest;
    uint32_t over[kOvers];
};
struct Top {
    uint32_t atMs;
    char text[20];
};
constexpr uint32_t kTops = 8;

portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Page page;
Top tops[kTops];
uint32_t topCount;
char line[384];  // the console's task alone writes here

void count(Page &p, int64_t now) {
    const uint32_t gap = static_cast<uint32_t>(now - p.last);
    if (gap > p.longest) {
        p.longest = gap;
        p.longestEnd = now;
    }
    for (size_t i = 0; i < kOvers; ++i) p.over[i] += gap >= 1000 * kOverMs[i];
}

// -1 while no playing page is open. FreeRTOS keeps 15 characters of a name.
long stackFree() {
    const TaskHandle_t task = xTaskGetHandle("drawPlayControl");
    return task == nullptr ? -1 : static_cast<long>(uxTaskGetStackHighWaterMark(task));
}

void sayTops() {
    Top kept[kTops];
    portENTER_CRITICAL(&lock);
    memcpy(kept, tops, sizeof kept);
    const uint32_t counted = topCount;
    portEXIT_CRITICAL(&lock);
    int used = snprintf(line, sizeof line, "\nRAD_BENCH_TOP {\"now_ms\":%lu,\"count\":%lu,\"tops\":[",
                        static_cast<unsigned long>(millis()), static_cast<unsigned long>(counted));
    const uint32_t first = counted > kTops ? counted - kTops : 0;
    for (uint32_t i = first; i < counted; ++i)
        used += snprintf(line + used, sizeof line - used, "%s[%lu,\"%s\"]", i == first ? "" : ",",
                         static_cast<unsigned long>(kept[i % kTops].atMs), kept[i % kTops].text);
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
}

bool heat(const char *words) {
    if (strcmp(words, "off") == 0) {
        driveGuard::benchHeat(0, 0);
        return true;
    }
    char *end = nullptr;
    const long celsius = strtol(words, &end, 10);
    const long percent = strtol(end, &end, 10);
    // Below the 80 C where play ends, and never more than the usual 50 %.
    if (*end != '\0' || celsius < 40 || celsius > 78 || percent < 1 || percent > 50) return false;
    driveGuard::benchHeat(static_cast<int>(celsius), static_cast<int>(percent));
    return true;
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

void benchPageTop(const char *text) {
    // The page draws again for every change it shows: only another line counts.
    portENTER_CRITICAL(&lock);
    if (topCount == 0 || strncmp(tops[(topCount - 1) % kTops].text, text, sizeof(Top::text) - 1) != 0) {
        Top &next = tops[topCount++ % kTops];
        next.atMs = static_cast<uint32_t>(esp_timer_get_time() / 1000);
        strlcpy(next.text, text, sizeof next.text);
    }
    portEXIT_CRITICAL(&lock);
}

bool benchPageCommand(const char *command) {
    if (strncmp(command, "benchheat ", 10) == 0) return heat(command + 10);
    if (strcmp(command, "benchpage top") == 0) {
        sayTops();
        return true;
    }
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
    int used = snprintf(line, sizeof line,
                        "\nRAD_BENCH_PAGE {\"what\":\"%s\",\"for_us\":%lld,\"rounds\":%lu,\"longest_us\":%lu,\"longest_end_us\":%lld,"
                        "\"stack_free\":%ld,\"over\":[",
                        reset ? "reset" : "since", static_cast<long long>(now - p.since), static_cast<unsigned long>(p.rounds),
                        static_cast<unsigned long>(p.longest), static_cast<long long>(p.longestEnd - p.since), stackFree());
    for (size_t i = 0; i < kOvers; ++i)
        used += snprintf(line + used, sizeof line - used, "%s%lu", i ? "," : "", static_cast<unsigned long>(p.over[i]));
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
    return true;
}
