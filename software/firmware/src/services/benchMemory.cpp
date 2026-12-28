// BENCH ONLY, never part of a release or a pull request.
#include "benchMemory.h"

#include <Arduino.h>
#include <esp_heap_caps.h>

#include <cstdlib>
#include <cstring>

#include "services/display.h"

namespace bench_memory {
namespace {

constexpr uint32_t caps = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;  // task stacks
constexpr uint32_t longestMs = 10000;
constexpr size_t most = 64;
void *kept[most];
size_t keptCount = 0;
uint32_t takenAt = 0;

void tell(const char *what) {
    Serial.printf("RAD_HOG %s largest=%u free=%u kept=%u\n", what,
                  unsigned(heap_caps_get_largest_free_block(caps)),
                  unsigned(heap_caps_get_free_size(caps)), unsigned(keptCount));
}

void release() {
    while (keptCount > 0) heap_caps_free(kept[--keptCount]);
}

// Cuts the large free blocks into pieces and keeps every second one. About
// half of what was free stays free, in pieces that are too small. All of it is
// held for a fraction of a millisecond.
void take(size_t under) {
    release();
    for (int round = 0; round < 6 && heap_caps_get_largest_free_block(caps) >= under; ++round) {
        void *spare[most];
        size_t spares = 0;
        while (spares < most && keptCount < most) {
            void *free = heap_caps_malloc(under - 96, caps);
            if (free == nullptr) break;
            spare[spares++] = free;
            void *keep = heap_caps_malloc(under - 96, caps);
            if (keep == nullptr) break;
            kept[keptCount++] = keep;
        }
        while (spares > 0) heap_caps_free(spare[--spares]);
    }
    takenAt = millis();
}

[[gnu::noinline]] void pixels() {
    constexpr size_t bytes = 128 * 64 / 8;
    static uint8_t copy[bytes];
    if (displayMutex == nullptr || xSemaphoreTake(displayMutex, pdMS_TO_TICKS(300)) != pdTRUE) return;
    memcpy(copy, display.getBufferPtr(), bytes);
    xSemaphoreGive(displayMutex);
    static const char digits[] = "0123456789abcdef";
    static char line[300];
    const unsigned long at = millis();
    for (int page = 0; page < 8; page++) {
        int used = snprintf(line, sizeof(line), "\nRAD_PIXELS %lu %d ", at, page);
        for (int x = 0; x < 128; x++) {
            line[used++] = digits[copy[page * 128 + x] >> 4];
            line[used++] = digits[copy[page * 128 + x] & 15];
        }
        line[used++] = '\n';
        Serial.write(reinterpret_cast<const uint8_t *>(line), used);
        vTaskDelay(1);
    }
}

}  // namespace

bool consoleCommand(const char *command) {
    if (strcmp(command, "screenbits") == 0) {
        pixels();
        return true;
    }
    if (strncmp(command, "hog", 3) != 0 || (command[3] != '\0' && command[3] != ' ')) return false;
    const char *rest = command + 3;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        tell("is");
    } else if (strcmp(rest, "off") == 0) {
        release();
        tell("off");
    } else {
        const long under = strtol(rest, nullptr, 10);
        if (under < 1000 || under > 8000) {
            Serial.println("RAD_HOG_ERROR");
            return true;
        }
        take(under);
        tell("on");
    }
    return true;
}

void consolePoll() {
    if (keptCount > 0 && millis() - takenAt > longestMs) {
        release();
        tell("late");
    }
}

}  // namespace bench_memory
