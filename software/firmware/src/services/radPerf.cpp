#include "radPerf.h"

#if defined(RAD_HIL_VARIANT) && defined(ARDUINO)
#include <Arduino.h>
#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#if __has_include(<freertos/idf_additions.h>)
#include <freertos/idf_additions.h>
#endif
#include <soc/soc_memory_layout.h>

// RAD_PERF records, one JSON object per line, all values integers:
//
//   memory  every heartbeat. int_* is internal RAM, ext_* is PSRAM (all zero
//           without it). *_min is the low-water mark since boot. ext_largest
//           is sent with the task report only: finding it walks the PSRAM heap.
//   frames  every heartbeat, one per mode that drew. `intervals` frames arrived
//           less than a second after the one before; `active_ms` is the sum of
//           those intervals, so intervals / active_ms is the frame rate while
//           the page was drawing. Longer waits are a page at rest, not a slow
//           frame. `timed` frames carry a draw time, summed in `draw_us`.
//   tasks   every sixth heartbeat. [name, stack bytes, least bytes ever free].
//
// The Test Rig harness (software/scripts/hil/perf.py) owns every budget.

namespace {

constexpr size_t kModes = 8;
constexpr size_t kModeName = 28;
constexpr uint32_t kTasksEvery = 6;
constexpr uint32_t kPauseMicros = 1000000;
constexpr size_t kLine = 640;
// What FreeRTOS fills a new stack with (tskSTACK_FILL_BYTE).
constexpr uint8_t kStackFill = 0xa5;
constexpr size_t kStackScanLimit = 64 * 1024;

struct ModeSlot {
    char name[kModeName] = {};
    std::atomic<uint32_t> frames{0};
    std::atomic<uint32_t> intervals{0};
    std::atomic<uint32_t> activeUs{0};
    std::atomic<uint32_t> gapMaxUs{0};
    std::atomic<uint32_t> timed{0};
    std::atomic<uint32_t> drawUs{0};
    std::atomic<uint32_t> drawMaxUs{0};
    std::atomic<uint32_t> lastUs{0};  // 0: no earlier frame to measure from
};

ModeSlot slots[kModes];
// The mode named by radPerfMode. It takes a slot only when it first draws, so
// states that pass through without drawing cost nothing.
char currentName[kModeName] = "startup";
std::atomic<int> current{-1};
portMUX_TYPE slotLock = portMUX_INITIALIZER_UNLOCKED;

void raisePeak(std::atomic<uint32_t>& peak, uint32_t value) {
    uint32_t seen = peak.load(std::memory_order_relaxed);
    while (value > seen && !peak.compare_exchange_weak(seen, value, std::memory_order_relaxed)) {
    }
}

// Mode names are printed inside JSON: keep letters, digits and . _ : - only.
void copyName(char* target, const char* mode) {
    size_t length = 0;
    for (; mode[length] != '\0' && length < kModeName - 1; ++length) {
        const char c = mode[length];
        const bool plain = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                           c == '.' || c == '_' || c == ':' || c == '-';
        target[length] = plain ? c : '_';
    }
    target[length] = '\0';
}

// Caller holds slotLock and passes a name made by copyName. Never fails: with
// every slot drawing, the last one collects what does not fit.
int slotFor(const char* name) {
    int unused = -1;
    int idle = -1;
    const int held = current.load(std::memory_order_relaxed);
    for (size_t i = 0; i < kModes; ++i) {
        if (std::strcmp(slots[i].name, name) == 0) return static_cast<int>(i);
        if (unused < 0 && slots[i].name[0] == '\0') unused = static_cast<int>(i);
        if (idle < 0 && static_cast<int>(i) != held && slots[i].frames.load(std::memory_order_relaxed) == 0) {
            idle = static_cast<int>(i);
        }
    }
    const int chosen = unused >= 0 ? unused : idle;
    if (chosen < 0) return static_cast<int>(kModes) - 1;
    std::memcpy(slots[chosen].name, name, kModeName);
    slots[chosen].lastUs.store(0, std::memory_order_relaxed);
    return chosen;
}

// One serial write per record, so another task's log cannot split the JSON.
// The leading newline separates it from a partial ordinary log line.
void send(const char* line, size_t length) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), length);
}

size_t append(char* line, size_t used, const char* format, ...) {
    if (used >= kLine) return used;
    va_list arguments;
    va_start(arguments, format);
    const int count = vsnprintf(line + used, kLine - used, format, arguments);
    va_end(arguments);
    if (count < 0 || static_cast<size_t>(count) >= kLine - used) return kLine;
    return used + static_cast<size_t>(count);
}

size_t begin(char* line, const char* event, uint32_t bootId, unsigned long long uptime) {
    return append(line, 0, "\nRAD_PERF {\"event\":\"%s\",\"schema\":1,\"boot_id\":%lu,\"uptime_ms\":%llu",
                  event, static_cast<unsigned long>(bootId), uptime);
}

void finish(char* line, size_t used) {
    used = append(line, used, "}\n");
    if (used < kLine) send(line, used);
}

void reportMemory(char* line, uint32_t bootId, unsigned long long uptime, bool walkPsram) {
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    size_t used = begin(line, "memory", bootId, uptime);
    used = append(line, used, ",\"int_total\":%u,\"int_free\":%u,\"int_largest\":%u,\"int_min\":%u",
                  static_cast<unsigned>(heap_caps_get_total_size(internal)),
                  static_cast<unsigned>(heap_caps_get_free_size(internal)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(internal)),
                  static_cast<unsigned>(heap_caps_get_minimum_free_size(internal)));
    const size_t external = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    used = append(line, used, ",\"ext_total\":%u,\"ext_free\":%u,\"ext_min\":%u",
                  static_cast<unsigned>(external),
                  static_cast<unsigned>(external ? heap_caps_get_free_size(MALLOC_CAP_SPIRAM) : 0),
                  static_cast<unsigned>(external ? heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM) : 0));
    if (external && walkPsram) {
        used = append(line, used, ",\"ext_largest\":%u",
                      static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)));
    }
    finish(line, used);
}

void reportFrames(char* line, uint32_t bootId, unsigned long long uptime) {
    for (size_t i = 0; i < kModes; ++i) {
        ModeSlot& slot = slots[i];
        if (slot.name[0] == '\0') continue;
        const uint32_t frames = slot.frames.exchange(0, std::memory_order_relaxed);
        const uint32_t intervals = slot.intervals.exchange(0, std::memory_order_relaxed);
        const uint32_t activeUs = slot.activeUs.exchange(0, std::memory_order_relaxed);
        const uint32_t gapMaxUs = slot.gapMaxUs.exchange(0, std::memory_order_relaxed);
        const uint32_t timed = slot.timed.exchange(0, std::memory_order_relaxed);
        const uint32_t drawUs = slot.drawUs.exchange(0, std::memory_order_relaxed);
        const uint32_t drawMaxUs = slot.drawMaxUs.exchange(0, std::memory_order_relaxed);
        if (frames == 0) {
            // Give a mode that stopped drawing its slot back, unless it is current.
            portENTER_CRITICAL(&slotLock);
            if (current.load(std::memory_order_relaxed) != static_cast<int>(i) &&
                slot.frames.load(std::memory_order_relaxed) == 0) {
                slot.name[0] = '\0';
            }
            portEXIT_CRITICAL(&slotLock);
            continue;
        }
        size_t used = begin(line, "frames", bootId, uptime);
        used = append(line, used,
                      ",\"mode\":\"%.27s\",\"frames\":%lu,\"intervals\":%lu,\"active_ms\":%lu,\"gap_max_us\":%lu,"
                      "\"timed\":%lu,\"draw_us\":%lu,\"draw_max_us\":%lu",
                      slot.name, static_cast<unsigned long>(frames), static_cast<unsigned long>(intervals),
                      static_cast<unsigned long>(activeUs / 1000), static_cast<unsigned long>(gapMaxUs),
                      static_cast<unsigned long>(timed), static_cast<unsigned long>(drawUs),
                      static_cast<unsigned long>(drawMaxUs));
        finish(line, used);
    }
}

// The bytes of a task's stack it has never used, or -1 when the task ended
// while it was being read. This is uxTaskGetStackHighWaterMark's own scan with
// every address checked first: a task can end between the lookup and the read,
// and its freed control block may then hold anything.
long unusedStack(const char* name, uint32_t stackBytes) {
    // FreeRTOS keeps a shorter name than this, and asserts on a longer query.
    if (std::strlen(name) >= configMAX_TASK_NAME_LEN) return -1;
    const TaskHandle_t task = xTaskGetHandle(name);
    if (task == nullptr) return -1;
    const uint8_t* stack = pxTaskGetStackStart(task);
    const size_t limit = stackBytes != 0 ? stackBytes : kStackScanLimit;
    size_t unusedBytes = 0;
    while (unusedBytes < limit && esp_ptr_byte_accessible(stack + unusedBytes) &&
           stack[unusedBytes] == kStackFill) {
        ++unusedBytes;
    }
    // Still the same live task: otherwise the bytes read were not its stack.
    if (xTaskGetHandle(name) != task || eTaskGetState(task) == eDeleted) return -1;
    return static_cast<long>(unusedBytes);
}

void reportTasks(char* line, uint32_t bootId, unsigned long long uptime, const RadPerfTask* tasks,
                 size_t taskCount) {
    size_t used = 0;
    size_t listed = 0;
    for (size_t i = 0; i < taskCount; ++i) {
        const long unusedBytes = unusedStack(tasks[i].name, tasks[i].stackBytes);
        if (unusedBytes < 0) continue;
        if (used == 0) {
            used = begin(line, "tasks", bootId, uptime);
            used = append(line, used, ",\"tasks\":[");
            listed = 0;
        }
        used = append(line, used, "%s[\"%s\",%lu,%ld]", listed ? "," : "", tasks[i].name,
                      static_cast<unsigned long>(tasks[i].stackBytes), unusedBytes);
        ++listed;
        if (used > kLine - 96) {
            used = append(line, used, "]");
            finish(line, used);
            used = 0;
        }
    }
    if (used != 0) {
        used = append(line, used, "]");
        finish(line, used);
    }
}

}  // namespace

void radPerfMode(const char* mode) {
    if (mode == nullptr || mode[0] == '\0') return;
    portENTER_CRITICAL(&slotLock);
    copyName(currentName, mode);
    current.store(-1, std::memory_order_relaxed);
    portEXIT_CRITICAL(&slotLock);
}

void radPerfFrame(uint32_t drawMicros, const char* mode) {
    int index;
    if (mode != nullptr && mode[0] != '\0') {
        char name[kModeName];
        copyName(name, mode);
        portENTER_CRITICAL(&slotLock);
        index = slotFor(name);
        portEXIT_CRITICAL(&slotLock);
    } else {
        index = current.load(std::memory_order_relaxed);
        if (index < 0) {
            portENTER_CRITICAL(&slotLock);
            index = slotFor(currentName);
            // The time away from this mode is not a frame interval.
            slots[index].lastUs.store(0, std::memory_order_relaxed);
            current.store(index, std::memory_order_relaxed);
            portEXIT_CRITICAL(&slotLock);
        }
    }
    ModeSlot& slot = slots[index];
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time()) | 1u;
    const uint32_t previous = slot.lastUs.exchange(now, std::memory_order_relaxed);
    slot.frames.fetch_add(1, std::memory_order_relaxed);
    if (previous != 0) {
        const uint32_t gap = now - previous;
        if (gap < kPauseMicros) {
            slot.intervals.fetch_add(1, std::memory_order_relaxed);
            slot.activeUs.fetch_add(gap, std::memory_order_relaxed);
            raisePeak(slot.gapMaxUs, gap);
        }
    }
    if (drawMicros != 0) {
        slot.timed.fetch_add(1, std::memory_order_relaxed);
        slot.drawUs.fetch_add(drawMicros, std::memory_order_relaxed);
        raisePeak(slot.drawMaxUs, drawMicros);
    }
}

void radPerfReport(uint32_t bootId, const RadPerfTask* tasks, size_t taskCount) {
    static uint32_t reports = 0;
    const bool withTasks = reports++ % kTasksEvery == 0;
    const unsigned long long uptime = static_cast<unsigned long long>(esp_timer_get_time() / 1000);
    char line[kLine];
    reportMemory(line, bootId, uptime, withTasks);
    reportFrames(line, bootId, uptime);
    if (withTasks && tasks != nullptr) reportTasks(line, bootId, uptime, tasks, taskCount);
}

RadPerfDraw::RadPerfDraw(const char* mode) : mode_(mode), started_(esp_timer_get_time()) {}

RadPerfDraw::~RadPerfDraw() {
    if (!counted_) return;
    const int64_t elapsed = esp_timer_get_time() - started_;
    radPerfFrame(elapsed > 0 ? static_cast<uint32_t>(elapsed) : 1u, mode_);
}

#endif
