#include "bench_blocks.h"

#include <Arduino.h>
#include <cstring>
#include <esp_attr.h>
#include <esp_debug_helpers.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <malloc.h>
#include <reent.h>
#include <soc/cpu.h>
#include <soc/soc_memory_types.h>

// Every allocation of ESP-IDF 4.4 ends in one of these (malloc, calloc and
// free of newlib included), and the linker sends each call here first
// (-Wl,--wrap in platformio.ini).
extern "C" {
void *__real_heap_caps_malloc(size_t size, uint32_t caps);
void *__real_heap_caps_malloc_default(size_t size);
void *__real_heap_caps_calloc(size_t n, size_t size, uint32_t caps);
void *__real_heap_caps_realloc(void *ptr, size_t size, uint32_t caps);
void *__real_heap_caps_realloc_default(void *ptr, size_t size);
void __real_heap_caps_free(void *ptr);
}

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
constexpr size_t kBig = 1024;
constexpr uint32_t kNone = 0xFF;

// The ring, in RTC slow memory: 32-bit words only.
//   0 moment (ms)   1 size | core << 20 | task << 24   2 free memory after it
//   3 its address   4 how long it lived (ms + 1; 0 = still there)   5.. callers
constexpr size_t kRingPcs = 7, kRingWords = 5 + kRingPcs, kRing = 150;
RTC_NOINIT_ATTR uint32_t ring[kRing][kRingWords];

// The blocks that are alive, and a copy of them from the lowest moment, both in
// the instruction memory left after the code: 32-bit words only as well.
//   0 address   1 size | task << 20 | next << 25 (low half)   2 moment (ms) | ring << 24   3.. callers
constexpr size_t kLivePcs = 3, kLiveWords = 3 + kLivePcs, kLive = 160;
constexpr size_t kHeads = 64;
volatile uint32_t *live = nullptr, *low = nullptr;
size_t liveRoom = 0;    // how many of the kLive entries fit into that memory
uint8_t heads[kHeads], nexts[kLive];
uint8_t freeHead = kNone;

struct TaskName {
    TaskHandle_t handle;
    char name[12];
};
constexpr size_t kTasks = 31;   // number 31 stands for all others
TaskName tasks[kTasks];
uint32_t taskCount = 0;

// malloc, calloc, realloc and their _r forms lie side by side in one file of
// the framework. They are the first caller of nearly every block and say
// nothing, so they are left out.
uintptr_t plainFrom = 0, plainTo = 0;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool on = false;   // plain: the functions in front of the allocator must not leave IRAM for it
uint32_t beganMs = 0, ranMs = 0;
uint32_t ringNext = 0, bigCount = 0, allCount = 0, isrCount = 0, lostCount = 0;
uint32_t aliveBytes = 0, aliveMost = 0;
uint32_t lowest = UINT32_MAX, lowestAt = 0, lowShot = UINT32_MAX, lowShotAt = 0, lowUsed = 0;
constexpr uint32_t kDip[] = {16384, 12288, 8192, 4096, 2048};
constexpr size_t kDips = sizeof kDip / sizeof kDip[0];
uint32_t dips[kDips];
uint32_t below = 0;   // one bit per limit that the free memory is under now

IRAM_ATTR uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }
IRAM_ATTR uint32_t slotOf(const void *ptr) {
    return ((reinterpret_cast<uintptr_t>(ptr) >> 2) * 2654435761u) >> 26;   // 64 lists
}

IRAM_ATTR uint32_t taskNumber() {
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    const char *name = pcTaskGetName(self);
    for (uint32_t i = 0; i < taskCount; ++i) {
        if (tasks[i].handle == self && tasks[i].name[0] == name[0] && tasks[i].name[1] == name[1] &&
            tasks[i].name[2] == name[2]) return i;
    }
    if (taskCount == kTasks) return kTasks;
    TaskName &added = tasks[taskCount];
    added.handle = self;
    size_t i = 0;
    for (; i + 1 < sizeof added.name && name[i] != '\0'; ++i) added.name[i] = name[i];
    added.name[i] = '\0';
    return taskCount++;
}

IRAM_ATTR void judge(uint32_t freeBytes) {
    for (size_t i = 0; i < kDips; ++i) {
        const uint32_t bit = 1u << i;
        if (freeBytes < kDip[i]) {
            if ((below & bit) == 0) dips[i]++;
            below |= bit;
        } else if (freeBytes > kDip[i] + 1024) {
            below &= ~bit;
        }
    }
}

// Copies what is alive. About 20 us with this core's interrupts off, and only
// when the memory falls at least 512 bytes under the lowest value so far.
IRAM_ATTR void shoot(uint32_t freeBytes, uint32_t at) {
    lowUsed = 0;
    for (size_t slot = 0; slot < kHeads; ++slot) {
        for (uint32_t i = heads[slot]; i != kNone; i = nexts[i]) {
            volatile uint32_t *from = live + i * kLiveWords, *to = low + lowUsed * kLiveWords;
            for (size_t w = 0; w < kLiveWords; ++w) to[w] = from[w];
            lowUsed++;
        }
    }
    lowShot = freeBytes;
    lowShotAt = at;
}

// A block that was just given out. Called straight from the function that the
// linker put in front of the allocator, so that the callers start behind it.
IRAM_ATTR __attribute__((noinline)) void note(void *ptr, size_t size) {
    if (ptr == nullptr || !esp_ptr_in_dram(ptr)) return;
    if (xPortInIsrContext()) {
        isrCount++;
        return;
    }
    uint32_t pcs[kRingPcs] = {};
    esp_backtrace_frame_t frame = {};
    esp_backtrace_get_start(&frame.pc, &frame.sp, &frame.next_pc);
    for (size_t i = 0; i < kRingPcs && frame.next_pc != 0;) {
        const uint32_t pc = esp_cpu_process_stack_pc(frame.next_pc);
        if (i != 0 || pc < plainFrom || pc >= plainTo) pcs[i++] = pc;
        if (!esp_backtrace_get_next_frame(&frame)) break;
    }
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal);
    const uint32_t at = now() - beganMs;
    portENTER_CRITICAL(&mux);
    if (on) {
        const uint32_t task = taskNumber();
        uint32_t record = kNone;
        allCount++;
        if (size >= kBig) {
            record = ringNext;
            ringNext = ringNext + 1 == kRing ? 0 : ringNext + 1;
            bigCount++;
            volatile uint32_t *row = ring[record];
            row[0] = at;
            row[1] = (size & 0xFFFFF) | (static_cast<uint32_t>(xPortGetCoreID()) << 20) | (task << 24);
            row[2] = freeBytes;
            row[3] = reinterpret_cast<uintptr_t>(ptr);
            row[4] = 0;
            for (size_t i = 0; i < kRingPcs; ++i) row[5 + i] = pcs[i];
        }
        const uint32_t i = freeHead;
        if (i == kNone) {
            lostCount++;
        } else {
            freeHead = nexts[i];
            const uint32_t slot = slotOf(ptr);
            nexts[i] = heads[slot];
            heads[slot] = i;
            volatile uint32_t *row = live + i * kLiveWords;
            row[0] = reinterpret_cast<uintptr_t>(ptr);
            row[1] = (size & 0xFFFFF) | (task << 24);
            row[2] = (at & 0xFFFFFF) | (record << 24);
            for (size_t w = 0; w < kLivePcs; ++w) row[3 + w] = pcs[w];
            aliveBytes += size;
            if (aliveBytes > aliveMost) aliveMost = aliveBytes;
        }
        if (freeBytes < lowest) {
            lowest = freeBytes;
            lowestAt = at;
        }
        if (freeBytes + 512 <= lowShot) shoot(freeBytes, at);
        judge(freeBytes);
    }
    portEXIT_CRITICAL(&mux);
}

// A block that is about to be given back.
IRAM_ATTR __attribute__((noinline)) void forget(void *ptr) {
    if (!esp_ptr_in_dram(ptr) || xPortInIsrContext()) return;
    const uint32_t at = now() - beganMs;
    portENTER_CRITICAL(&mux);
    const uint32_t slot = slotOf(ptr);
    uint32_t before = kNone;
    for (uint32_t i = heads[slot]; i != kNone; before = i, i = nexts[i]) {
        volatile uint32_t *row = live + i * kLiveWords;
        if (row[0] != reinterpret_cast<uintptr_t>(ptr)) continue;
        const uint32_t record = row[2] >> 24;
        if (record != kNone && ring[record][3] == row[0]) {
            volatile uint32_t *big = ring[record];
            big[4] = at - big[0] + 1;
        }
        aliveBytes -= row[1] & 0xFFFFF;
        if (before == kNone) heads[slot] = nexts[i];
        else nexts[before] = nexts[i];
        nexts[i] = freeHead;
        freeHead = i;
        break;
    }
    if (below != 0) judge(heap_caps_get_free_size(kInternal));
    portEXIT_CRITICAL(&mux);
}

uint32_t *codeWords(size_t words) {
    auto *buffer = static_cast<uint32_t *>(
        __real_heap_caps_malloc(words * sizeof(uint32_t), MALLOC_CAP_EXEC | MALLOC_CAP_32BIT));
    // Once the instruction memory is full, ESP-IDF serves this from data memory
    // through its second address. That is the memory being measured: not ours.
    if (buffer != nullptr && esp_ptr_in_diram_iram(buffer)) {
        __real_heap_caps_free(buffer);
        return nullptr;
    }
    return buffer;
}

void begin() {
    for (size_t room = kLive; liveRoom == 0 && room >= 48; room -= 16) {
        uint32_t *both = codeWords(2 * room * kLiveWords);
        if (both == nullptr) continue;
        live = both;
        low = both + room * kLiveWords;
        liveRoom = room;
    }
    if (liveRoom == 0) {
        Serial.printf("\nRAD_BLOCKS {\"event\":\"refused\",\"why\":\"no room\"}\n");
        return;
    }
    const uintptr_t plain[] = {reinterpret_cast<uintptr_t>(&malloc), reinterpret_cast<uintptr_t>(&calloc),
                               reinterpret_cast<uintptr_t>(&realloc), reinterpret_cast<uintptr_t>(&_malloc_r),
                               reinterpret_cast<uintptr_t>(&_calloc_r), reinterpret_cast<uintptr_t>(&_realloc_r)};
    plainFrom = plainTo = plain[0];
    for (const uintptr_t at : plain) {
        plainFrom = min(plainFrom, at);
        plainTo = max(plainTo, at);
    }
    plainTo = plainTo - plainFrom < 1024 ? plainTo + 80 : plainFrom;
    on = false;
    portENTER_CRITICAL(&mux);
    for (size_t i = 0; i < kHeads; ++i) heads[i] = kNone;
    for (size_t i = 0; i < liveRoom; ++i) nexts[i] = i + 1 < liveRoom ? i + 1 : kNone;
    freeHead = 0;
    taskCount = ringNext = bigCount = allCount = isrCount = lostCount = 0;
    aliveBytes = aliveMost = lowestAt = lowShotAt = lowUsed = below = 0;
    lowest = lowShot = UINT32_MAX;
    for (uint32_t &count : dips) count = 0;
    beganMs = now();
    ranMs = 0;
    portEXIT_CRITICAL(&mux);
    Serial.printf("\nRAD_BLOCKS {\"event\":\"on\",\"room\":%u,\"uptime_ms\":%lu,\"free\":%u,\"largest\":%u,\"sum_of_lowest\":%u}\n",
                  static_cast<unsigned>(liveRoom), static_cast<unsigned long>(millis()),
                  static_cast<unsigned>(heap_caps_get_free_size(kInternal)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(kInternal)),
                  static_cast<unsigned>(heap_caps_get_minimum_free_size(kInternal)));
    on = true;
}

void end() {
    if (on) {
        on = false;
        ranMs = now() - beganMs;
    }
    Serial.printf("\nRAD_BLOCKS {\"event\":\"off\",\"ran_ms\":%lu}\n", static_cast<unsigned long>(ranMs));
}

const char *nameOf(uint32_t task) { return task < taskCount ? tasks[task].name : "other"; }

void say(const char *text, int size, size_t room) {
    if (size > 0) Serial.write(reinterpret_cast<const uint8_t *>(text), min<size_t>(size, room - 1));
}

// Only while nothing is noted: the numbers stand still, and the drawing is over.
void show() {
    static char line[200];
    if (live == nullptr || on) {
        Serial.printf("\nRAD_BLOCKS {\"event\":\"refused\",\"why\":\"%s\"}\n", on ? "it is on" : "never on");
        return;
    }
    say(line, snprintf(line, sizeof line,
        "\nRAD_BLOCKS {\"event\":\"seen\",\"ran_ms\":%lu,\"all\":%lu,\"big\":%lu,\"isr\":%lu,\"lost\":%lu,",
        static_cast<unsigned long>(ranMs), static_cast<unsigned long>(allCount), static_cast<unsigned long>(bigCount),
        static_cast<unsigned long>(isrCount), static_cast<unsigned long>(lostCount)), sizeof line);
    say(line, snprintf(line, sizeof line,
        "\"alive_most\":%lu,\"lowest\":%lu,\"lowest_at\":%lu,\"copied_at\":%lu,\"dips\":[%lu,%lu,%lu,%lu,%lu]}\n",
        static_cast<unsigned long>(aliveMost), static_cast<unsigned long>(lowest),
        static_cast<unsigned long>(lowestAt), static_cast<unsigned long>(lowShotAt),
        static_cast<unsigned long>(dips[0]), static_cast<unsigned long>(dips[1]), static_cast<unsigned long>(dips[2]),
        static_cast<unsigned long>(dips[3]), static_cast<unsigned long>(dips[4])), sizeof line);
    const uint32_t kept = bigCount < kRing ? bigCount : kRing;
    for (uint32_t n = 0; n < kept; ++n) {
        const volatile uint32_t *row = ring[(ringNext + kRing - kept + n) % kRing];
        int size = snprintf(line, sizeof line, "RAD_BLOCK big %lu %lu %lu %ld %lu %s",
                            static_cast<unsigned long>(row[0]), static_cast<unsigned long>(row[1] & 0xFFFFF),
                            static_cast<unsigned long>(row[2]), static_cast<long>(row[4]) - 1,
                            static_cast<unsigned long>((row[1] >> 20) & 1), nameOf(row[1] >> 24));
        for (size_t i = 0; i < kRingPcs && size < static_cast<int>(sizeof line) - 12; ++i)
            size += snprintf(line + size, sizeof line - size, " %lx", static_cast<unsigned long>(row[5 + i]));
        line[size++] = '\n';
        say(line, size, sizeof line);
        if (n % 16 == 15) vTaskDelay(pdMS_TO_TICKS(20));
    }
    for (uint32_t n = 0; n < lowUsed; ++n) {
        const volatile uint32_t *row = low + n * kLiveWords;
        int size = snprintf(line, sizeof line, "RAD_BLOCK low %lu %lu %s",
                            static_cast<unsigned long>(row[1] & 0xFFFFF),
                            static_cast<unsigned long>(lowShotAt - (row[2] & 0xFFFFFF)), nameOf(row[1] >> 24));
        for (size_t i = 0; i < kLivePcs && size < static_cast<int>(sizeof line) - 12; ++i)
            size += snprintf(line + size, sizeof line - size, " %lx", static_cast<unsigned long>(row[3 + i]));
        line[size++] = '\n';
        say(line, size, sizeof line);
        if (n % 16 == 15) vTaskDelay(pdMS_TO_TICKS(20));
    }
    Serial.printf("\nRAD_BLOCKS {\"event\":\"end\",\"big\":%lu,\"low\":%lu}\n", static_cast<unsigned long>(kept),
                  static_cast<unsigned long>(lowUsed));
}
}  // namespace

extern "C" {
IRAM_ATTR void *__wrap_heap_caps_malloc(size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_malloc(size, caps);
    if (on) note(ptr, size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_malloc_default(size_t size) {
    void *ptr = __real_heap_caps_malloc_default(size);
    if (on) note(ptr, size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_calloc(size_t n, size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_calloc(n, size, caps);
    if (on) note(ptr, n * size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_realloc(void *ptr, size_t size, uint32_t caps) {
    if (ptr != nullptr && on) forget(ptr);
    void *result = __real_heap_caps_realloc(ptr, size, caps);
    if (on) note(result, size);
    return result;
}
IRAM_ATTR void *__wrap_heap_caps_realloc_default(void *ptr, size_t size) {
    if (ptr != nullptr && on) forget(ptr);
    void *result = __real_heap_caps_realloc_default(ptr, size);
    if (on) note(result, size);
    return result;
}
IRAM_ATTR void __wrap_heap_caps_free(void *ptr) {
    if (ptr != nullptr && on) forget(ptr);
    __real_heap_caps_free(ptr);
}
}

bool benchBlocksCommand(const char *command) {
    if (strcmp(command, "benchblocks on") == 0) begin();
    else if (strcmp(command, "benchblocks off") == 0) end();
    else if (strcmp(command, "benchblocks show") == 0) show();
    else return false;
    return true;
}
