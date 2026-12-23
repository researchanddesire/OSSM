#include "radPerf.h"

#if defined(RAD_HIL_VARIANT) && defined(ARDUINO)
#include <Arduino.h>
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
//           on a board without it). *_min is the low-water mark since boot.
//           ext_largest is sent every sixth heartbeat only: finding it walks
//           the PSRAM heap.
//   frames  for each mode that drew since its last record. `intervals` frames
//           arrived less than a second after the one before; `active_ms` is
//           the sum of those intervals, so intervals / active_ms is the frame
//           rate while the page was drawing. Longer waits are a page at rest,
//           not a slow frame. `timed` frames carry a draw time, summed in
//           `draw_us`.
//   tasks   [name, stack bytes, least bytes ever free] for the next few tasks
//           of the product's table, so the whole table takes about 30 seconds.
//
// A heartbeat sends little: one memory record, at most two frames records and
// one short tasks record. The console is shared with the health records and
// the application's own logs. Where it is the chip's USB serial port (the
// Lockbox), it is a short queue that loses data when it fills: there, each
// record waits for the queue to drain and is left out unless there is room to
// spare. A record that is left out costs nothing: counts keep adding up.
//
// Mode and task names go into the JSON as they are: use letters, digits, space
// and . _ : - only. The harness drops a record with any other name.
//
// The Test Rig harness (software/scripts/hil/perf.py) owns every budget.
// Keep this small: the Trainer's 4 MB image has little room left.

namespace {

constexpr size_t kModes = 8;
constexpr size_t kModeName = 28;
constexpr uint32_t kPsramEvery = 6;
constexpr int kFramesPerReport = 2;
constexpr size_t kTasksPerReport = 8;
constexpr uint32_t kPauseMicros = 1000000;
constexpr size_t kLine = 640;
// What FreeRTOS fills a new stack with (tskSTACK_FILL_BYTE).
constexpr uint8_t kStackFill = 0xa5;
constexpr size_t kStackScanLimit = 64 * 1024;

struct ModeCounts {
    uint32_t frames;
    uint32_t intervals;
    uint32_t activeUs;
    uint32_t gapMaxUs;
    uint32_t timed;
    uint32_t drawUs;
    uint32_t drawMaxUs;
};

struct ModeSlot {
    char name[kModeName];
    ModeCounts counts;
    uint32_t lastUs;  // 0: no earlier frame to measure from
};

// Everything below is read and written under slotLock.
ModeSlot slots[kModes];
// The mode named by radPerfMode. It takes a slot only when it first draws, so
// states that pass through without drawing cost nothing.
char currentName[kModeName] = "startup";
int current = -1;
portMUX_TYPE slotLock = portMUX_INITIALIZER_UNLOCKED;

// Caller holds slotLock. A slot keeps the first kModeName - 1 characters of a
// name. Never fails: with every slot drawing, the last one collects what does
// not fit.
int slotFor(const char* name) {
    int chosen = -1;
    for (int i = 0; i < static_cast<int>(kModes); ++i) {
        if (std::strncmp(slots[i].name, name, kModeName - 1) == 0) return i;
        // Prefer an unused slot, then one whose mode has stopped drawing.
        if (slots[i].name[0] == '\0') {
            if (chosen < 0 || slots[chosen].name[0] != '\0') chosen = i;
        } else if (chosen < 0 && i != current && slots[i].counts.frames == 0) {
            chosen = i;
        }
    }
    if (chosen < 0) return static_cast<int>(kModes) - 1;
    std::memset(&slots[chosen], 0, sizeof(ModeSlot));
    strlcpy(slots[chosen].name, name, kModeName);
    return chosen;
}

#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
// Room the console queue keeps for a health record and the application's logs.
constexpr int kConsoleReserve = 1024;

bool consoleReady() {
    vTaskDelay(pdMS_TO_TICKS(20));
    return Serial.availableForWrite() >= static_cast<int>(kLine) + kConsoleReserve;
}
#else
// A UART console blocks the writer at its own pace and loses nothing.
bool consoleReady() { return true; }
#endif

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

// One serial write per record, so another task's log cannot split the JSON.
// The leading newline separates it from a partial ordinary log line.
void finish(char* line, size_t used, const char* tail) {
    used = append(line, used, "%s", tail);
    if (used < kLine) Serial.write(reinterpret_cast<const uint8_t*>(line), used);
}

void reportMemory(char* line, uint32_t bootId, unsigned long long uptime, bool walkPsram) {
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    size_t used = begin(line, "memory", bootId, uptime);
    used = append(line, used, ",\"int_total\":%u,\"int_free\":%u,\"int_largest\":%u,\"int_min\":%u",
                  static_cast<unsigned>(heap_caps_get_total_size(internal)),
                  static_cast<unsigned>(heap_caps_get_free_size(internal)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(internal)),
                  static_cast<unsigned>(heap_caps_get_minimum_free_size(internal)));
#if defined(BOARD_HAS_PSRAM)
    used = append(line, used, ",\"ext_total\":%u,\"ext_free\":%u,\"ext_min\":%u",
                  static_cast<unsigned>(heap_caps_get_total_size(MALLOC_CAP_SPIRAM)),
                  static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)),
                  static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM)));
    if (walkPsram) {
        used = append(line, used, ",\"ext_largest\":%u",
                      static_cast<unsigned>(heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM)));
    }
    finish(line, used, "}\n");
#else
    (void)walkPsram;
    finish(line, used, ",\"ext_total\":0,\"ext_free\":0,\"ext_min\":0}\n");
#endif
}

// At most kFramesPerReport modes a call, starting one slot further each time.
// A mode that has to wait keeps counting and is sent whole on a later call.
void reportFrames(char* line, uint32_t bootId, unsigned long long uptime, uint32_t reports) {
    int sent = 0;
    for (size_t step = 0; step < kModes; ++step) {
        const int i = static_cast<int>((reports + step) % kModes);
        char name[kModeName];
        // Asked before the counts are taken, so a mode that is not sent loses none.
        const bool room = sent < kFramesPerReport && slots[i].counts.frames != 0 && consoleReady();
        portENTER_CRITICAL(&slotLock);
        const ModeCounts counts = slots[i].counts;
        std::memcpy(name, slots[i].name, kModeName);
        const bool send = room && counts.frames != 0;
        if (send) std::memset(&slots[i].counts, 0, sizeof(ModeCounts));
        // Give a mode that stopped drawing its slot back, unless it is current.
        if (counts.frames == 0 && i != current) slots[i].name[0] = '\0';
        portEXIT_CRITICAL(&slotLock);
        if (!send) continue;
        ++sent;
        size_t used = begin(line, "frames", bootId, uptime);
        used = append(line, used,
                      ",\"mode\":\"%s\",\"frames\":%lu,\"intervals\":%lu,\"active_ms\":%lu,\"gap_max_us\":%lu,"
                      "\"timed\":%lu,\"draw_us\":%lu,\"draw_max_us\":%lu",
                      name, static_cast<unsigned long>(counts.frames), static_cast<unsigned long>(counts.intervals),
                      static_cast<unsigned long>(counts.activeUs / 1000),
                      static_cast<unsigned long>(counts.gapMaxUs), static_cast<unsigned long>(counts.timed),
                      static_cast<unsigned long>(counts.drawUs), static_cast<unsigned long>(counts.drawMaxUs));
        finish(line, used, "}\n");
    }
}

// The bytes of a task's stack it has never used, or -1 when the task is not
// running or ended while it was being read. This is the scan behind
// uxTaskGetStackHighWaterMark with every address checked first: a task can end
// between the lookup and the read, and its freed control block may then hold
// anything.
long unusedStack(const RadPerfTask& listed) {
    // FreeRTOS keeps a shorter name than this, and asserts on a longer query.
    if (std::strlen(listed.name) >= configMAX_TASK_NAME_LEN) return -1;
    const TaskHandle_t task = xTaskGetHandle(listed.name);
    if (task == nullptr) return -1;
    const uint8_t* stack = pxTaskGetStackStart(task);
    const size_t limit = listed.stackBytes != 0 ? listed.stackBytes : kStackScanLimit;
    size_t unusedBytes = 0;
    while (unusedBytes < limit && esp_ptr_byte_accessible(stack + unusedBytes) &&
           stack[unusedBytes] == kStackFill) {
        ++unusedBytes;
    }
    // Still known to the kernel, so its stack was not freed while it was read.
    if (xTaskGetHandle(listed.name) != task) return -1;
    return static_cast<long>(unusedBytes);
}

// The next kTasksPerReport entries of the table, in one record. Entries whose
// task is not running are skipped, so a record can be short or left out.
void reportTasks(char* line, uint32_t bootId, unsigned long long uptime, const RadPerfTask* tasks,
                 size_t taskCount) {
    static size_t next = 0;
    size_t used = 0;
    for (size_t step = 0; step < kTasksPerReport && step < taskCount; ++step) {
        const RadPerfTask& listed = tasks[next];
        next = (next + 1) % taskCount;
        const long unusedBytes = unusedStack(listed);
        if (unusedBytes < 0) continue;
        const bool first = used == 0;
        if (first) used = append(line, begin(line, "tasks", bootId, uptime), ",\"tasks\":[");
        // Bench only, never merged: a fourth value, the microseconds this task has
        // run since boot. With IDLE0 and IDLE1 that is the idle time of each core.
        uint32_t ran = 0;
        if (const TaskHandle_t task = xTaskGetHandle(listed.name)) {
            TaskStatus_t info;
            vTaskGetInfo(task, &info, pdFALSE, eReady);
            ran = info.ulRunTimeCounter;
        }
        used = append(line, used, "%s[\"%s\",%lu,%ld,%lu]", first ? "" : ",", listed.name,
                      static_cast<unsigned long>(listed.stackBytes), unusedBytes, static_cast<unsigned long>(ran));
    }
    if (used != 0) finish(line, used, "]}\n");
}

}  // namespace

void radPerfMode(const char* mode) {
    if (mode == nullptr || mode[0] == '\0') return;
    portENTER_CRITICAL(&slotLock);
    strlcpy(currentName, mode, kModeName);
    current = -1;
    portEXIT_CRITICAL(&slotLock);
}

void radPerfFrame(uint32_t drawMicros, const char* mode) {
    const bool named = mode != nullptr && mode[0] != '\0';
    const uint32_t now = static_cast<uint32_t>(esp_timer_get_time()) | 1u;
    portENTER_CRITICAL(&slotLock);
    int index = named ? slotFor(mode) : current;
    if (index < 0) {
        // The current mode's first frame. The time away from a mode is not a
        // frame interval, so it starts without an earlier frame.
        index = slotFor(currentName);
        slots[index].lastUs = 0;
        current = index;
    }
    ModeSlot& slot = slots[index];
    ++slot.counts.frames;
    // Two tasks drawing in one mode can arrive out of order: that wraps to a
    // long gap and is left out like any other pause.
    const uint32_t gap = now - slot.lastUs;
    if (slot.lastUs != 0 && gap < kPauseMicros) {
        ++slot.counts.intervals;
        slot.counts.activeUs += gap;
        if (gap > slot.counts.gapMaxUs) slot.counts.gapMaxUs = gap;
    }
    slot.lastUs = now;
    if (drawMicros != 0) {
        ++slot.counts.timed;
        slot.counts.drawUs += drawMicros;
        if (drawMicros > slot.counts.drawMaxUs) slot.counts.drawMaxUs = drawMicros;
    }
    portEXIT_CRITICAL(&slotLock);
}

void radPerfReport(uint32_t bootId, const RadPerfTask* tasks, size_t taskCount) {
    static uint32_t reports = 0;
    const unsigned long long uptime = static_cast<unsigned long long>(esp_timer_get_time() / 1000);
    char line[kLine];
    if (consoleReady()) reportMemory(line, bootId, uptime, reports % kPsramEvery == 0);
    reportFrames(line, bootId, uptime, reports);
    if (tasks != nullptr && taskCount != 0 && consoleReady()) {
        reportTasks(line, bootId, uptime, tasks, taskCount);
    }
    ++reports;
}

RadPerfDraw::RadPerfDraw(const char* mode) : mode_(mode), started_(esp_timer_get_time()) {}

RadPerfDraw::~RadPerfDraw() {
    if (!counted_) return;
    const int64_t elapsed = esp_timer_get_time() - started_;
    radPerfFrame(elapsed > 0 ? static_cast<uint32_t>(elapsed) : 1u, mode_);
}

#endif
