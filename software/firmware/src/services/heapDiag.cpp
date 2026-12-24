#include "heapDiag.h"

#ifdef OSSM_HEAP_DIAG_ACTIVE
#include <Arduino.h>
#include <esp_attr.h>
#include <esp_debug_helpers.h>
#include <esp_heap_caps.h>
#include <esp_heap_trace.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <multi_heap.h>
#include <soc/soc_memory_types.h>
#include <sys/queue.h>

#include <strings.h>

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "utils/alloc_watch.h"

// ESP-IDF 4.4.7 (espressif32@6.12.0) keeps the list of heaps and the TLSF
// pool private. These mirror components/heap/heap_private.h, multi_heap.c and
// heap_tlsf.h of that release, so the block walk below reads the allocator's
// own block list under its own lock. A different IDF needs these checked;
// takeSnapshot() refuses a heap whose numbers do not add up.
extern "C" {
struct ossm_heap_t {
    uint32_t caps[3];  // SOC_MEMORY_TYPE_NO_PRIOS
    intptr_t start;
    intptr_t end;
    portMUX_TYPE heap_mux;
    multi_heap_handle_t heap;
    SLIST_ENTRY(ossm_heap_t) next;
};
SLIST_HEAD(ossm_heap_list, ossm_heap_t);
extern ossm_heap_list registered_heaps;

struct ossm_multi_heap_t {
    void *lock;
    size_t free_bytes;
    size_t minimum_free_bytes;
    size_t pool_size;
    void *heap_data;  // tlsf_t
};

void multi_heap_internal_lock(multi_heap_handle_t heap);
void multi_heap_internal_unlock(multi_heap_handle_t heap);
void *tlsf_get_pool(void *tlsf);
typedef void (*tlsf_walker)(void *ptr, size_t size, int used, void *user);
void tlsf_walk_pool(void *pool, tlsf_walker walker, void *user);
}

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

// --- Block snapshots -------------------------------------------------------
// The buffers live in the IRAM heap left after the code (about 9 KB at
// 0x4009xxxx), which nothing else in this firmware allocates from, so a
// snapshot takes no internal data RAM. They are allocated once at boot and
// kept. MALLOC_CAP_EXEC alone is not enough: once the IRAM heap is full,
// ESP-IDF serves EXEC requests from the data RAM that also has an
// instruction-bus alias (D/IRAM, 0x3FFE0000-0x3FFFFFFF), which is the very
// heap being measured, so such a buffer is given back. IRAM only takes
// aligned 32-bit loads and stores: every access below is a uint32_t, and
// nothing calls memcpy/memset on these buffers.
//
// Encoding, one 32-bit word per block, in address order:
//   region start: kRegion | index, then the region's start address
//   re-anchor:    kAnchor, then an absolute block address (gap too large)
//   large block:  kLarge, then the size in bytes (size too large)
//   block:        (gap / 4) << 16 | (size / 4) << 1 | used
// where gap is the distance from the previous block's data pointer (or from
// the region start). ESP32 internal heaps are under 128 KB, so the escapes
// are for safety only.
constexpr uint32_t kRegion = 0xFFFF0000u;
constexpr uint32_t kAnchor = 0xFFFE0000u;
constexpr uint32_t kLarge = 0xFFFD0000u;

struct Snapshot {
    const char *tag;
    uint32_t *words = nullptr;
    uint32_t capacity = 0;
    uint32_t used = 0;
    uint32_t dropped = 0;
    uint32_t atMs = 0;
    uint32_t freeBytes = 0;
    uint32_t largest = 0;
    uint32_t blocks = 0;
    uint32_t lockUs = 0;  // longest time one heap's lock was held for the walk
    bool valid = false;
};

struct Walk {
    Snapshot *snap;
    uintptr_t previous;
    uint32_t freeBytes;
};

IRAM_ATTR inline void put(Snapshot *s, uint32_t word) {
    if (s->used < s->capacity) s->words[s->used++] = word;
    else s->dropped++;
}

IRAM_ATTR void walker(void *ptr, size_t size, int used, void *user) {
    Walk *w = static_cast<Walk *>(user);
    Snapshot *s = w->snap;
    if (s->used + 3 > s->capacity) {
        s->dropped++;
        return;
    }
    const uintptr_t at = reinterpret_cast<uintptr_t>(ptr);
    uint32_t gap = (at - w->previous) >> 2;
    if (at < w->previous || gap > 0xFFFE) {
        put(s, kAnchor);
        put(s, static_cast<uint32_t>(at));
        gap = 0;
    }
    uint32_t words = size >> 2;
    if (words > 0x7FFF) {
        put(s, kLarge);
        put(s, static_cast<uint32_t>(size));
        words = 0x7FFF;
    }
    put(s, (gap << 16) | (words << 1) | (used ? 1u : 0u));
    w->previous = at;
    s->blocks++;
    if (!used) w->freeBytes += size;
}

bool isInternalData(const ossm_heap_t *heap) {
    const uint32_t all = heap->caps[0] | heap->caps[1] | heap->caps[2];
    return heap->heap != nullptr && (all & kInternal) == kInternal;
}

// Walks every internal data heap under its own lock. Interrupts on this core
// are off for one heap's walk at a time (tens of microseconds, like a malloc
// of a large block); nothing is printed or allocated while a lock is held.
void takeSnapshot(Snapshot &s) {
    if (!s.words) return;
    s.used = 0;
    s.dropped = 0;
    s.blocks = 0;
    s.lockUs = 0;
    s.atMs = millis();
    s.freeBytes = heap_caps_get_free_size(kInternal);
    s.largest = heap_caps_get_largest_free_block(kInternal);
    uint32_t index = 0;
    ossm_heap_t *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        const uint32_t thisIndex = index++;
        if (!isInternalData(heap)) continue;
        if (s.used + 2 > s.capacity) {
            s.dropped++;
            continue;
        }
        put(&s, kRegion | thisIndex);
        put(&s, static_cast<uint32_t>(heap->start));
        auto *control = reinterpret_cast<ossm_multi_heap_t *>(heap->heap);
        Walk walk{&s, static_cast<uintptr_t>(heap->start), 0};
        const int64_t before = esp_timer_get_time();
        multi_heap_internal_lock(heap->heap);
        const size_t expectedFree = control->free_bytes;
        tlsf_walk_pool(tlsf_get_pool(control->heap_data), walker, &walk);
        multi_heap_internal_unlock(heap->heap);
        const uint32_t held = static_cast<uint32_t>(esp_timer_get_time() - before);
        if (held > s.lockUs) s.lockUs = held;
        // The walk's free bytes exclude TLSF's per-block header; a large
        // difference means the mirrored structures do not match this IDF.
        if (walk.freeBytes > expectedFree + 4096 || walk.freeBytes + 4096 < expectedFree) {
            esp_rom_printf("RAD_HDIAG layout_mismatch heap=%u walked=%u expected=%u\n",
                           unsigned(thisIndex), unsigned(walk.freeBytes), unsigned(expectedFree));
        }
    }
    s.valid = true;
}

// A map of a busy heap has 600-700 blocks; a smaller buffer would drop some.
uint32_t *iramWords(uint32_t &capacity) {
    for (uint32_t words : {1024u, 896u, 768u}) {
        auto *buffer = static_cast<uint32_t *>(
            heap_caps_malloc(words * sizeof(uint32_t), MALLOC_CAP_EXEC | MALLOC_CAP_32BIT));
        if (buffer && esp_ptr_in_diram_iram(buffer)) {
            free(buffer);  // data RAM through its instruction alias: not ours to take
            continue;
        }
        if (buffer) {
            capacity = words;
            return buffer;
        }
    }
    capacity = 0;
    return nullptr;
}

// Free bytes in the IRAM-only heap (not the D/IRAM alias of data RAM).
uint32_t iramOnlyFree() {
    uint32_t total = 0;
    ossm_heap_t *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        if (heap->heap && esp_ptr_in_iram(reinterpret_cast<void *>(heap->start)) &&
            !esp_ptr_in_diram_iram(reinterpret_cast<void *>(heap->start)))
            total += multi_heap_free_size(heap->heap);
    }
    return total;
}

// In order of value: the map `heapmap` prints, the lowest largest block (what
// the rig's floor checks), then the lowest free total if IRAM has room left.
Snapshot nowSnap{"now"};
Snapshot lowFree{"minfree"};
Snapshot lowLargest{"minlargest"};
uint32_t lowFreeSeen = UINT32_MAX;
uint32_t lowLargestSeen = UINT32_MAX;
uint32_t lastLowSnapshotMs = 0;
uint32_t lastPollMs = 0;
uint32_t lastTimelineMs = 0;
bool timeline = true;

// --- Output ----------------------------------------------------------------
void line(const char *text, size_t size) { Serial.write(reinterpret_cast<const uint8_t *>(text), size); }

template <typename... Args>
void say(const char *format, Args... args) {
    char text[200];
    const int size = snprintf(text, sizeof(text), format, args...);
    if (size > 0) line(text, size < int(sizeof(text)) ? size_t(size) : sizeof(text) - 1);
}

void printRegions(const char *tag) {
    uint32_t index = 0;
    ossm_heap_t *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        const uint32_t thisIndex = index++;
        if (heap->heap == nullptr) continue;
        multi_heap_info_t info;
        multi_heap_get_info(heap->heap, &info);
        const uint32_t all = heap->caps[0] | heap->caps[1] | heap->caps[2];
        say("RAD_HREG %s %u %08x %08x %08x %u %u %u %u %u %u\n", tag, unsigned(thisIndex),
            unsigned(heap->start), unsigned(heap->end), unsigned(all),
            unsigned(info.total_free_bytes), unsigned(info.largest_free_block),
            unsigned(info.minimum_free_bytes), unsigned(info.allocated_blocks),
            unsigned(info.free_blocks), unsigned(info.total_blocks));
    }
}

void printSnapshot(const Snapshot &s) {
    if (!s.valid) {
        say("RAD_HSNAP %s none\n", s.tag);
        return;
    }
    say("RAD_HSNAP %s %u %u %u %u %u %u\n", s.tag, unsigned(s.atMs), unsigned(s.freeBytes),
        unsigned(s.largest), unsigned(s.blocks), unsigned(s.dropped), unsigned(s.lockUs));
    char text[220];
    size_t size = 0;
    uint32_t region = 0;
    uintptr_t previous = 0;
    auto flush = [&]() {
        if (size) {
            text[size++] = '\n';
            line(text, size);
            size = 0;
        }
    };
    auto start = [&]() { size = snprintf(text, sizeof(text), "RAD_HMAP %s %u", s.tag, unsigned(region)); };
    uint32_t pendingSize = 0;
    for (uint32_t i = 0; i < s.used; i++) {
        const uint32_t word = s.words[i];
        if ((word & 0xFFFF0000u) == kRegion && i + 1 < s.used) {
            flush();
            region = word & 0xFFFF;
            previous = s.words[++i];
            continue;
        }
        if (word == kAnchor && i + 1 < s.used) {
            previous = s.words[++i];
            continue;  // the next block word carries a gap of 0
        }
        if (word == kLarge && i + 1 < s.used) {
            pendingSize = s.words[++i];
            continue;
        }
        const uintptr_t at = previous + ((word >> 16) << 2);
        const uint32_t bytes = pendingSize ? pendingSize : ((word >> 1) & 0x7FFF) << 2;
        pendingSize = 0;
        previous = at;
        if (!size) start();
        size += snprintf(text + size, sizeof(text) - size, " %x:%u%c", unsigned(at), unsigned(bytes),
                         (word & 1) ? 'u' : 'f');
        if (size > sizeof(text) - 32) flush();
    }
    flush();
    say("RAD_HSNAP %s end\n", s.tag);
}

// --- Stacks of tasks that have ended ------------------------------------------
// uxTaskGetSystemState() lists only tasks that still exist, and the tasks with
// the largest stacks (start-up, pairing, MQTT start, homing) end within
// seconds. FreeRTOS calls vPortCleanUpTCB() (FREERTOS_ENABLE_STATIC_TASK_CLEAN_UP
// in sdkconfig.heapdiag.defaults) just before it frees a task's stack; the
// deepest use of each task name is kept here and printed by `heaptasks`.
struct EndedTask {
    char name[configMAX_TASK_NAME_LEN];
    uint32_t stackBytes;
    uint32_t leastLeft;
    uint32_t ended;
};
constexpr size_t kEndedTasks = 40;
DRAM_ATTR EndedTask endedTasks[kEndedTasks];
portMUX_TYPE endedMux = portMUX_INITIALIZER_UNLOCKED;

// 0 for a stack that is not a heap block (a static stack).
uint32_t stackBlockBytes(const uint8_t *base) {
    const ossm_heap_t *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        if (heap->heap && intptr_t(base) >= heap->start && intptr_t(base) < heap->end)
            return heap_caps_get_allocated_size(const_cast<uint8_t *>(base));
    }
    return 0;
}

void noteEndedTask(TaskHandle_t task) {
    const char *name = pcTaskGetName(task);
    uint8_t *base = pxTaskGetStackStart(task);
    if (!name || !base) return;
    const uint32_t left = uxTaskGetStackHighWaterMark(task);
    const uint32_t bytes = stackBlockBytes(base);
    portENTER_CRITICAL(&endedMux);
    for (EndedTask &e : endedTasks) {
        if (e.name[0] && strncmp(e.name, name, sizeof(e.name)) != 0) continue;
        if (!e.name[0]) {
            strlcpy(e.name, name, sizeof(e.name));
            e.leastLeft = UINT32_MAX;
        }
        e.stackBytes = bytes;
        if (left < e.leastLeft) e.leastLeft = left;
        e.ended++;
        break;
    }
    portEXIT_CRITICAL(&endedMux);
}

void printTasks() {
    for (size_t i = 0; i < kEndedTasks; i++) {
        portENTER_CRITICAL(&endedMux);
        const EndedTask e = endedTasks[i];
        portEXIT_CRITICAL(&endedMux);
        if (!e.name[0]) break;
        say("RAD_HSTACK ended %s %u %u %u\n", e.name, unsigned(e.stackBytes), unsigned(e.leastLeft),
            unsigned(e.ended));
    }
    const UBaseType_t count = uxTaskGetNumberOfTasks() + 4;
    auto *tasks = static_cast<TaskStatus_t *>(malloc(count * sizeof(TaskStatus_t)));
    if (!tasks) {
        say("RAD_HTASK none\n");
        return;
    }
    const UBaseType_t found = uxTaskGetSystemState(tasks, count, nullptr);
    for (UBaseType_t i = 0; i < found; i++) {
        const TaskStatus_t &t = tasks[i];
#if configTASKLIST_INCLUDE_COREID
        const int core = int(t.xCoreID);
#else
        const int core = -2;
#endif
        say("RAD_HTASK %s %u %d %u %08x %u %08x\n", t.pcTaskName, unsigned(t.uxCurrentPriority),
            core, unsigned(t.eCurrentState), unsigned(uintptr_t(t.pxStackBase)),
            unsigned(t.usStackHighWaterMark), unsigned(uintptr_t(t.xHandle)));
        say("RAD_HSTACK live %s %u %u 0\n", t.pcTaskName,
            unsigned(stackBlockBytes(t.pxStackBase)), unsigned(t.usStackHighWaterMark));
    }
    free(tasks);
    say("RAD_HTASK end %u\n", unsigned(found));
}

// --- Heap tracing ------------------------------------------------------------
// Records live in RTC slow memory: no internal data RAM, and both cores can
// write it. Leak mode keeps a record only while its block is allocated. The
// records are split in two halves: the trace runs in one while the other is
// printed, so a rolling trace misses only the allocations of the few
// microseconds it takes to switch. A half switches at half full: printing it
// takes about 0.3 s, and the low-priority task that switches can wait longer
// than that during a TLS handshake, so the other half needs the room. (A full
// half drops its oldest record for every new allocation, and the block it
// described goes unnamed; the dump line then shows 64 records.)
// Tracing adds a short critical section to every malloc and free.
//
// Every boot traces from setup() until kDefaultBootTraceStopMs (Wi-Fi, MQTT
// and the first BLE advertising fit), unless the previous boot armed another
// window (`heaptrace boot`) or none (`heaptrace noboot`).
constexpr size_t kRecords = 7680 / sizeof(heap_trace_record_t) / 2;  // per half
constexpr size_t kRollAt = kRecords / 2;
#ifndef OSSM_HEAP_DIAG_BOOT_TRACE_MS
#define OSSM_HEAP_DIAG_BOOT_TRACE_MS 90000
#endif
constexpr uint32_t kDefaultBootTraceStopMs = OSSM_HEAP_DIAG_BOOT_TRACE_MS;
constexpr uint32_t kNoBootTrace = UINT32_MAX;
RTC_NOINIT_ATTR heap_trace_record_t records[2][kRecords];
// A trace the next boot should start by itself (`heaptrace boot`).
constexpr uint32_t kBootMagic = 0x48545243;  // "HTRC"
RTC_NOINIT_ATTR uint32_t bootTraceMagic;
RTC_NOINIT_ATTR uint32_t bootTraceStartMs;
RTC_NOINIT_ATTR uint32_t bootTraceStopMs;
bool traceReady = false;
bool tracing = false;
bool rolling = false;
int activeHalf = 0;
uint32_t windows = 0;
uint32_t pendingStartMs = 0;
uint32_t pendingStopMs = 0;
uint32_t traceStartedMs = 0;
heap_trace_mode_t traceMode = HEAP_TRACE_LEAKS;

bool useHalf(int half) {
    activeHalf = half;
    return heap_trace_init_standalone(records[half], kRecords) == ESP_OK;
}

void traceStart(heap_trace_mode_t mode, bool roll, bool quiet = false) {
    if (!traceReady || tracing) return;
    traceMode = mode;
    rolling = roll && mode == HEAP_TRACE_LEAKS;
    if (heap_trace_start(mode) == ESP_OK) {
        tracing = true;
        traceStartedMs = millis();
        windows++;
        if (!quiet)
            say("RAD_HTRACEINFO started %u %s %u %s\n", unsigned(traceStartedMs),
                mode == HEAP_TRACE_ALL ? "all" : "leaks", unsigned(kRecords), rolling ? "rolling" : "once");
    }
}

void traceStop() {
    if (!tracing) return;
    heap_trace_stop();
    tracing = false;
    say("RAD_HTRACEINFO stopped %u %u\n", unsigned(millis()), unsigned(heap_trace_get_count()));
}

// Prints one half. Nothing writes it meanwhile: the trace is stopped or runs
// in the other half.
void printRecords(int half, size_t count, uint32_t startedMs, uint32_t endedMs, const char *state) {
    say("RAD_HTRACEINFO dump %u %u %u %s %u\n", unsigned(count), unsigned(startedMs), unsigned(endedMs), state,
        unsigned(windows));
    for (size_t i = 0; i < count && i < kRecords; i++) {
        const heap_trace_record_t &r = records[half][i];
        char text[200];
        int size = snprintf(text, sizeof(text), "RAD_HTRACE %u %08x %08x %u", unsigned(i),
                            unsigned(r.ccount), unsigned(uintptr_t(r.address)), unsigned(r.size));
        for (int f = 0; f < CONFIG_HEAP_TRACING_STACK_DEPTH && size < int(sizeof(text)) - 12; f++)
            size += snprintf(text + size, sizeof(text) - size, " %08x", unsigned(uintptr_t(r.alloced_by[f])));
        if (traceMode == HEAP_TRACE_ALL) {
            for (int f = 0; f < 2 && size < int(sizeof(text)) - 12; f++)
                size += snprintf(text + size, sizeof(text) - size, " f%08x", unsigned(uintptr_t(r.freed_by[f])));
        }
        text[size++] = '\n';
        line(text, size);
    }
    say("RAD_HTRACEINFO end\n");
}

// Switches the running trace to the other half and prints the one it left.
void traceRoll() {
    const size_t count = heap_trace_get_count();
    heap_trace_stop();
    const int full = activeHalf;
    const uint32_t started = traceStartedMs;
    const uint32_t ended = millis();
    useHalf(full ^ 1);
    heap_trace_start(traceMode);
    traceStartedMs = ended;
    windows++;
    printRecords(full, count, started, ended, "rolled");
}

void traceDump() {
    if (tracing) {
        traceRoll();
        return;
    }
    printRecords(activeHalf, heap_trace_get_count(), traceStartedMs, millis(), "stopped");
}

// --- Failed allocations -------------------------------------------------------
std::atomic<uint32_t> failures{0};

void onAllocFailed(size_t size, uint32_t caps, const char *function) {
    failures++;
    noteFailedAllocation();
    // ROM printing only: this runs in whatever task asked, and must not
    // allocate or take the Serial driver's lock.
    const char *task = pcTaskGetTaskName(nullptr);
    esp_rom_printf("\nRAD_HFAIL %u %u %08x %s %u %u %s\n", unsigned(xTaskGetTickCount()), unsigned(size),
                   unsigned(caps), function ? function : "?",
                   unsigned(heap_caps_get_free_size(kInternal)),
                   unsigned(heap_caps_get_largest_free_block(kInternal)), task ? task : "?");
    esp_backtrace_print(8);
}

bool unsignedAfter(const char *command, const char *name, uint32_t &value, const char *&rest) {
    const size_t length = strlen(name);
    if (strncmp(command, name, length) != 0 || command[length] != ' ') return false;
    char *end = nullptr;
    const unsigned long parsed = strtoul(command + length + 1, &end, 10);
    if (end == command + length + 1) return false;
    value = uint32_t(parsed);
    rest = end;
    return true;
}
// Capabilities that some registered heap has (0 until heapDiagStart()).
DRAM_ATTR uint32_t heldCaps = 0;
}  // namespace

extern "C" void vPortCleanUpTCB(void *tcb) { noteEndedTask(static_cast<TaskHandle_t>(tcb)); }

// --- Allocations the IDF trace would miss -------------------------------------
// ESP-IDF 4.4 traces only what goes through malloc, realloc, free and
// heap_caps_malloc/realloc/free (components/heap wraps those at link time).
// heap_caps_calloc and the "prefer" variants call heap_caps.c's own static
// functions, so mbedTLS, NimBLE, lwIP and the Wi-Fi driver would allocate
// untraced. This build wraps them as well (-Wl,--wrap in platformio.ini) and
// sends them through heap_caps_malloc, which is traced. The result is the
// same: the same heaps in the same order, zeroed for calloc, NULL when
// nothing fits. A preference for a capability no heap has (PSRAM and 8-bit
// IRAM on this board) is skipped, so a miss there is not reported to the
// failed-allocation hook; any other preference that fails is reported.
extern "C" {
static inline __attribute__((always_inline)) void *ossm_heapdiag_prefer(size_t bytes, size_t num, va_list args) {
    void *result = nullptr;
    while (num--) {
        const uint32_t caps = va_arg(args, uint32_t);
        if (num > 0 && heldCaps != 0 && (caps & ~heldCaps) != 0) continue;
        result = heap_caps_malloc(bytes, caps);
        if (result != nullptr || bytes == 0) break;
    }
    return result;
}

IRAM_ATTR void *__wrap_heap_caps_calloc(size_t n, size_t size, uint32_t caps) {
    size_t bytes;
    if (__builtin_mul_overflow(n, size, &bytes)) return nullptr;
    void *result = heap_caps_malloc(bytes, caps);
    if (result != nullptr) bzero(result, bytes);
    return result;
}

IRAM_ATTR void *__wrap_heap_caps_malloc_prefer(size_t size, size_t num, ...) {
    va_list args;
    va_start(args, num);
    void *result = ossm_heapdiag_prefer(size, num, args);
    va_end(args);
    return result;
}

IRAM_ATTR void *__wrap_heap_caps_calloc_prefer(size_t n, size_t size, size_t num, ...) {
    size_t bytes;
    if (__builtin_mul_overflow(n, size, &bytes)) return nullptr;
    va_list args;
    va_start(args, num);
    void *result = ossm_heapdiag_prefer(bytes, num, args);
    va_end(args);
    if (result != nullptr) bzero(result, bytes);
    return result;
}
}

void heapDiagStart() {
    uint32_t held = 0;
    ossm_heap_t *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        for (uint32_t caps : heap->caps) held |= caps;
    }
    heldCaps = held;
    heap_caps_register_failed_alloc_callback(onAllocFailed);
    nowSnap.words = iramWords(nowSnap.capacity);
    lowLargest.words = iramWords(lowLargest.capacity);
    lowFree.words = iramWords(lowFree.capacity);
    traceReady = useHalf(0);
    if (bootTraceMagic == kBootMagic) {
        bootTraceMagic = 0;
        pendingStartMs = bootTraceStartMs;
        pendingStopMs = bootTraceStopMs;
    } else {
        pendingStartMs = 0;
        pendingStopMs = kDefaultBootTraceStopMs;
    }
    if (pendingStartMs == 0) {
        // Serial is not up yet: started quietly, the RAD_HDIAG line below says so.
        traceStart(HEAP_TRACE_LEAKS, true, true);
    } else if (pendingStartMs == kNoBootTrace) {
        pendingStartMs = pendingStopMs = 0;
    }
    esp_rom_printf("RAD_HDIAG start records=%u snapshot_words=%u,%u,%u iram_free=%u boot_trace=%u..%u "
                   "tracing=%u\n",
                   unsigned(kRecords), unsigned(nowSnap.capacity), unsigned(lowLargest.capacity),
                   unsigned(lowFree.capacity), unsigned(iramOnlyFree()),
                   unsigned(pendingStartMs), unsigned(pendingStopMs), unsigned(tracing));
}

void heapDiagPoll() {
    const uint32_t now = millis();
    if (pendingStartMs && now >= pendingStartMs && !tracing) {
        pendingStartMs = 0;
        traceStart(HEAP_TRACE_LEAKS, true);
    }
    if (pendingStopMs && now >= pendingStopMs) {
        pendingStopMs = 0;
        if (tracing) {
            // The end of the boot window: print what is still allocated.
            traceStop();
            traceDump();
        }
    }
    if (tracing && rolling && heap_trace_get_count() >= kRollAt) traceRoll();
    if (now - lastPollMs < 100) return;
    lastPollMs = now;
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal);
    const uint32_t largest = heap_caps_get_largest_free_block(kInternal);
    if (now - lastLowSnapshotMs >= 100) {
        if (freeBytes + 256 <= lowFreeSeen) {
            lowFreeSeen = freeBytes;
            takeSnapshot(lowFree);
            lastLowSnapshotMs = now;
        } else if (largest + 256 <= lowLargestSeen) {
            lowLargestSeen = largest;
            takeSnapshot(lowLargest);
            lastLowSnapshotMs = now;
        }
    }
    if (timeline && now - lastTimelineMs >= 1000) {
        lastTimelineMs = now;
        multi_heap_info_t info;
        heap_caps_get_info(&info, kInternal);
        say("RAD_HEAPT %u %u %u %u %u %u %u\n", unsigned(now), unsigned(info.total_free_bytes),
            unsigned(info.largest_free_block), unsigned(info.minimum_free_bytes),
            unsigned(info.allocated_blocks), unsigned(info.free_blocks), unsigned(failures.load()));
    }
}

bool heapDiagCommand(const char *command) {
    uint32_t value = 0;
    const char *rest = nullptr;
    if (strcmp(command, "heapmap") == 0) {
        printRegions("now");
        takeSnapshot(nowSnap);
        printSnapshot(nowSnap);
    } else if (strcmp(command, "heapmin") == 0) {
        printSnapshot(lowFree);
        printSnapshot(lowLargest);
    } else if (strcmp(command, "heapreset") == 0) {
        lowFreeSeen = lowLargestSeen = UINT32_MAX;
        lowFree.valid = lowLargest.valid = false;
        say("RAD_HDIAG reset %u\n", unsigned(millis()));
    } else if (strcmp(command, "heaptasks") == 0) {
        printTasks();
    } else if (strcmp(command, "heaptl on") == 0 || strcmp(command, "heaptl off") == 0) {
        timeline = command[8] == 'n';
    } else if (strcmp(command, "heaptrace start") == 0) {
        pendingStopMs = 0;
        traceStart(HEAP_TRACE_LEAKS, true);
    } else if (strcmp(command, "heaptrace once") == 0) {
        pendingStopMs = 0;
        traceStart(HEAP_TRACE_LEAKS, false);
    } else if (strcmp(command, "heaptrace all") == 0) {
        pendingStopMs = 0;
        traceStart(HEAP_TRACE_ALL, false);
    } else if (strcmp(command, "heaptrace stop") == 0) {
        pendingStopMs = 0;
        traceStop();
    } else if (strcmp(command, "heaptrace dump") == 0) {
        traceDump();
    } else if (strcmp(command, "heaptrace noboot") == 0) {
        bootTraceStartMs = kNoBootTrace;
        bootTraceStopMs = 0;
        bootTraceMagic = kBootMagic;
        say("RAD_HDIAG boot_trace off\n");
    } else if (unsignedAfter(command, "heaptrace boot", value, rest)) {
        // heaptrace boot <startMs> [stopMs]: armed for the next boot only.
        bootTraceStartMs = value;
        bootTraceStopMs = rest && *rest ? strtoul(rest, nullptr, 10) : 0;
        bootTraceMagic = kBootMagic;
        say("RAD_HDIAG boot_trace %u %u\n", unsigned(bootTraceStartMs), unsigned(bootTraceStopMs));
    } else if (strcmp(command, "heapdiag") == 0) {
        say("RAD_HDIAG status records=%u tracing=%u rolling=%u windows=%u stop_at=%u count=%u failures=%u "
            "snapshot_words=%u,%u,%u iram_free=%u\n",
            unsigned(kRecords), unsigned(tracing), unsigned(rolling), unsigned(windows), unsigned(pendingStopMs),
            unsigned(heap_trace_get_count()), unsigned(failures.load()), unsigned(nowSnap.capacity),
            unsigned(lowLargest.capacity), unsigned(lowFree.capacity), unsigned(iramOnlyFree()));
    } else {
        return false;
    }
    return true;
}
#endif
