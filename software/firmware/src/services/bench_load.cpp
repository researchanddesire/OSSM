#include "bench_load.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_spi_flash.h>

#include <algorithm>
#include <atomic>
#include <cstring>

#include "FirmwareUpdateRuntime.h"
#include "bench_update.h"
#include "utils/update.h"

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

// The released image of 1.0.81 for the 16 MB OSSM.
constexpr uint32_t kSize = 2191296;
constexpr const char *kSha256 = "34fea37f0bd5ae60ea7b819874509ed82658cc51a743f359c381fdad8733ddd0";
char address[220] = "";

std::atomic<bool> loading{false};
volatile bool looking = false;
volatile uint32_t low = UINT32_MAX;       // the least free memory since the last look
volatile uint32_t lowAt = 0;
volatile uint32_t refused = 0, refusedSize = 0;

// One load.
constexpr uint32_t kSteps[] = {10, 20, 50, 100, 200, 500, 1000};
constexpr size_t kGaps = sizeof kSteps / sizeof kSteps[0] + 1;
struct Numbers {
    uint32_t began, first, last, ended, slowest, bytes, pieces;
    uint32_t freeBefore, largestBefore, lowOpen, lowOpenAt, freeLeast, largestLeast;
    uint32_t rooms, roomLeast, roomSmall;
    uint32_t gaps[kGaps];
    bool passed;
} numbers = {};
void *held = nullptr;
void *blocks[24] = {};

unsigned long ul(uint32_t value) { return value; }

// After every allocation of the whole firmware while a load runs. Two tasks at once can lose a reading, never invent one.
IRAM_ATTR void look(const void *block, size_t size) {
    if (!looking || size == 0 || xPortInIsrContext() || !spi_flash_cache_enabled()) return;
    if (block == nullptr) {
        refused = refused + 1;
        refusedSize = size;
    }
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal);
    if (freeBytes < low) {
        low = freeBytes;
        lowAt = millis();
    }
}
}  // namespace

// Every allocation of ESP-IDF 4.4 ends in one of these. The linker sends them here first (-Wl,--wrap).
extern "C" {
void *__real_heap_caps_malloc(size_t size, uint32_t caps);
void *__real_heap_caps_malloc_default(size_t size);
void *__real_heap_caps_calloc(size_t n, size_t size, uint32_t caps);
void *__real_heap_caps_realloc(void *ptr, size_t size, uint32_t caps);
void *__real_heap_caps_realloc_default(void *ptr, size_t size);
IRAM_ATTR void *__wrap_heap_caps_malloc(size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_malloc(size, caps);
    look(ptr, size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_malloc_default(size_t size) {
    void *ptr = __real_heap_caps_malloc_default(size);
    look(ptr, size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_calloc(size_t n, size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_calloc(n, size, caps);
    look(ptr, n * size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_realloc(void *old, size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_realloc(old, size, caps);
    look(ptr, size);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_realloc_default(void *old, size_t size) {
    void *ptr = __real_heap_caps_realloc_default(old, size);
    look(ptr, size);
    return ptr;
}
}

namespace bench {
Thrown thrown;

// Update takes one sector of memory here.
bool Thrown::begin(std::size_t, int) {
    held = malloc(SPI_FLASH_SEC_SIZE);
    return held != nullptr;
}

std::size_t Thrown::write(std::uint8_t *, std::size_t size) {
    const uint32_t at = millis();
    if (numbers.pieces++ == 0) {
        numbers.first = at;
        numbers.lowOpen = low;
        numbers.lowOpenAt = lowAt;
        low = UINT32_MAX;
    } else {
        const uint32_t gap = at - numbers.last;
        numbers.slowest = std::max(numbers.slowest, gap);
        size_t bin = 0;
        while (bin + 1 < kGaps && gap >= kSteps[bin]) ++bin;
        numbers.gaps[bin]++;
    }
    numbers.last = at;
    numbers.bytes += size;
    // What is left while a piece of the answer is held.
    numbers.freeLeast = std::min<uint32_t>(numbers.freeLeast, heap_caps_get_free_size(kInternal));
    numbers.largestLeast = std::min<uint32_t>(numbers.largestLeast, heap_caps_get_largest_free_block(kInternal));
    return size;
}

std::size_t Thrown::room(std::size_t bytes) {
    numbers.rooms++;
    numbers.roomLeast = std::min<uint32_t>(numbers.roomLeast, bytes);
#if __has_include("ArtifactParts.h")
    if (bytes < firmware::parts::blockFor(firmware::parts::LARGEST)) numbers.roomSmall++;
#endif
    return bytes;
}

void Thrown::abort() {
    free(held);
    held = nullptr;
}

bool Thrown::end(bool) {
    abort();
    return true;
}
}  // namespace bench

void benchBegin(firmware::Decision &decision) {
    decision = {};
    decision.shouldUpdate = true;
    decision.artifacts[0].role = "application";
    decision.artifacts[0].url = address;
    decision.artifacts[0].sha256 = kSha256;
    decision.artifacts[0].sizeBytes = kSize;
    decision.artifactCount = 1;
    numbers = {};
    numbers.began = millis();
    numbers.freeLeast = numbers.largestLeast = numbers.roomLeast = UINT32_MAX;
    numbers.freeBefore = heap_caps_get_free_size(kInternal);
    numbers.largestBefore = heap_caps_get_largest_free_block(kInternal);
    refused = refusedSize = 0;
    low = UINT32_MAX;
    looking = true;
}

void benchPassed() { numbers.passed = true; }

BenchUntilHere::~BenchUntilHere() {
    looking = false;
    numbers.ended = millis();
    const uint32_t lowest = low;
    const Numbers &n = numbers;
    const bool read = n.pieces > 0;
#if __has_include("ArtifactParts.h")
    const uint32_t part = firmware::parts::LARGEST;
#else
    const uint32_t part = 0;
#endif
    Serial.printf("\nRAD_BENCH_LOAD {\"ok\":%s,\"part\":%lu,\"bytes\":%lu,\"of\":%lu,\"open_ms\":%lu,\"read_ms\":%lu,"
                  "\"all_ms\":%lu,\"pieces\":%lu,\"slowest_ms\":%lu,\"gaps\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu],"
                  "\"before\":[%lu,%lu],\"low_open\":%lu,\"low_open_ms\":%lu,\"low_read\":%lu,\"held\":[%lu,%lu],"
                  "\"rooms\":[%lu,%lu,%lu],\"refused\":%lu,\"refused_size\":%lu,\"stack_left\":%u}\n",
                  n.passed ? "true" : "false", ul(part), ul(n.bytes), ul(kSize), ul((read ? n.first : n.ended) - n.began),
                  ul(n.last - n.first), ul(n.ended - n.began), ul(n.pieces), ul(n.slowest), ul(n.gaps[0]),
                  ul(n.gaps[1]), ul(n.gaps[2]), ul(n.gaps[3]), ul(n.gaps[4]), ul(n.gaps[5]), ul(n.gaps[6]), ul(n.gaps[7]),
                  ul(n.freeBefore), ul(n.largestBefore), ul(read ? n.lowOpen : lowest),
                  ul((read ? n.lowOpenAt : lowAt) - n.began), ul(read ? lowest : 0), ul(read ? n.freeLeast : 0),
                  ul(read ? n.largestLeast : 0), ul(n.rooms), ul(n.rooms ? n.roomLeast : 0), ul(n.roomSmall), ul(refused),
                  ul(refusedSize), unsigned(uxTaskGetStackHighWaterMark(nullptr)));
}

void benchEnd() {
    if (numbers.began == 0) Serial.printf("\nRAD_BENCH_LOAD {\"ok\":false,\"why\":\"no memory for the task\"}\n");
    loading = false;
}

bool benchLoadCommand(const char *command) {
    if (strcmp(command, "from") == 0) {
        if (!loading) address[0] = '\0';
    } else if (strncmp(command, "from ", 5) == 0) {
        if (!loading) strlcat(address, command + 5, sizeof address);
    } else if (strncmp(command, "part ", 5) == 0) {
#if __has_include("ArtifactParts.h")
        const int size = atoi(command + 5);
        if (!loading && size >= 1024 && size <= 16384) firmware::parts::LARGEST = size;
        Serial.printf("\nRAD_BENCH_PART %lu\n", ul(firmware::parts::LARGEST));
#endif
        return true;
    } else if (strncmp(command, "hold ", 5) == 0) {
        size_t have = 0;
        if (!loading) {
            for (void *&block : blocks) {
                free(block);
                block = nullptr;
            }
            const size_t want = std::min<size_t>(atoi(command + 5) / 1024, sizeof blocks / sizeof blocks[0]);
            while (have < want && (blocks[have] = malloc(1024)) != nullptr) ++have;
        }
        Serial.printf("\nRAD_BENCH_HOLD {\"kb\":%u,\"free\":%u,\"largest\":%u}\n", unsigned(have),
                      unsigned(heap_caps_get_free_size(kInternal)), unsigned(heap_caps_get_largest_free_block(kInternal)));
        return true;
    } else if (strcmp(command, "load") == 0) {
        if (address[0] == '\0' || loading.exchange(true)) {
            Serial.printf("\nRAD_BENCH_LOAD {\"ok\":false,\"why\":\"%s\"}\n", address[0] ? "one runs" : "no address");
        } else {
            numbers = {};
            ossmStartInstall();
        }
        return true;
    } else {
        return false;
    }
    Serial.printf("\nRAD_BENCH_FROM %u\n", unsigned(strlen(address)));
    return true;
}
