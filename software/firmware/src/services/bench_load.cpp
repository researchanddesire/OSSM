#include "bench_load.h"

#include <Arduino.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_image_format.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_rom_crc.h>
#include <esp_spi_flash.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <mbedtls/sha256.h>

#include <algorithm>
#include <atomic>
#include <cstring>

#include "FirmwareUpdateRuntime.h"
#include "bench_update.h"
#include "utils/update.h"

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

#ifdef BENCH_REAL
constexpr bool kReal = true;   // the load is installed and started, as a customer's update is
#else
constexpr bool kReal = false;
#endif

// The released file for the slot that the next update goes into: 1.0.81 for the 16 MB OSSM, 1.0.80 for the one with 4 MB.
struct File {
    uint32_t size;
    const char *sha256, *version;
};
const File &file() {
    static const File large = {2191296, "34fea37f0bd5ae60ea7b819874509ed82658cc51a743f359c381fdad8733ddd0", "1.0.81"};
    static const File small = {1816448, "714a07db14771669328683eaf2bcea78783a8f7cd2948b0ae83265990cf420f5", "1.0.80"};
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    return next != nullptr && next->size >= 0x780000 ? large : small;
}
char address[220] = "";

std::atomic<bool> loading{false};
volatile bool looking = false;
volatile uint32_t low = UINT32_MAX;       // the least free memory since the last look
volatile uint32_t lowAt = 0;
volatile uint32_t refused = 0, refusedSize = 0;
volatile uint32_t asked = 0;              // the largest block since the last look

// One load.
constexpr uint32_t kSteps[] = {10, 20, 50, 100, 200, 500, 1000};
constexpr size_t kGaps = sizeof kSteps / sizeof kSteps[0] + 1;
struct Numbers {
    uint32_t began, first, last, ended, slowest, bytes, pieces;
    uint32_t freeBefore, largestBefore, lowOpen, lowOpenAt, freeLeast, largestLeast;
    uint32_t rooms, roomLeast, roomSmall, askedOpen;
    uint32_t gaps[kGaps];
    bool passed;
    uint32_t stackRead, checkMs, recordBefore, recordAfter, written;
    bool slotRight, slotCannotStart, imageRight;
    // Each look at the memory before a connection opens, and what the opening left at its lowest.
    struct Look { uint32_t at, bytes, free, largest, low, took; bool may, joined; } looks[7];
    uint32_t lookCount, lowRead;
    int32_t opening;
} numbers = {};
void *held = nullptr;
void *blocks[24] = {};

unsigned long ul(uint32_t value) { return value; }
const char *word(bool value) { return value ? "true" : "false"; }

uint32_t cutAt = 0, dropAt = 0;                // bytes of the next load
uint32_t dropMs = 0;                           // how long it leaves the Wi-Fi
std::atomic<uint32_t> joinAt{0};
const esp_partition_t *slot = nullptr;         // the next load writes into it
bool writes = false;                           // this load does
unsigned char keptBack[16];                    // the file's first bytes, which Update doesn't write

// 1: the Wi-Fi wakes for every beacon that announces packets, 2: for every third beacon, as the firmware sets it.
int wifiSleep() {
    wifi_ps_type_t type = WIFI_PS_NONE;
    esp_wifi_get_ps(&type);
    return int(type);
}

// The record of the slot to start from: both of its sectors.
uint32_t startRecord() {
    const esp_partition_t *record =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, nullptr);
    uint32_t crc = 0;
    unsigned char bytes[64];
    if (record == nullptr) return 0;
    for (uint32_t at = 0; at < record->size; at += sizeof bytes) {
        if (esp_partition_read(record, at, bytes, sizeof bytes) != ESP_OK) return 0;
        crc = esp_rom_crc32_le(crc, bytes, sizeof bytes);
    }
    return crc;
}

// Of what lies in the slot now, for the script to compare with its copy.
uint32_t slotSum(const esp_partition_t *part, uint32_t size) {
    static unsigned char bytes[1024];
    uint32_t crc = 0;
    for (uint32_t at = 0; at < size; at += sizeof bytes) {
        if (esp_partition_read(part, at, bytes, sizeof bytes) != ESP_OK) return 0;
        crc = esp_rom_crc32_le(crc, bytes, sizeof bytes);
    }
    return crc;
}

// Ends the connection to the storage as a router would. MQTT is paused and uses another port.
void cutConnection() {
    for (int fd = LWIP_SOCKET_OFFSET; fd < LWIP_SOCKET_OFFSET + CONFIG_LWIP_MAX_SOCKETS; ++fd) {
        sockaddr_storage peer = {};
        socklen_t size = sizeof peer;
        if (getpeername(fd, reinterpret_cast<sockaddr *>(&peer), &size) == 0 &&
            reinterpret_cast<const sockaddr_in &>(peer).sin_port == htons(443))
            shutdown(fd, SHUT_RDWR);
    }
}

// In place of Update.end(), which checks the slot and makes it the one to start.
void checkSlot() {
    numbers.stackRead = uxTaskGetStackHighWaterMark(nullptr);
    const uint32_t started = millis();
    Update.abort();
    auto *buffer = static_cast<unsigned char *>(malloc(SPI_FLASH_SEC_SIZE));
    if (buffer != nullptr) {
        static mbedtls_sha256_context sha;
        mbedtls_sha256_init(&sha);
        mbedtls_sha256_starts_ret(&sha, 0);
        numbers.slotCannotStart = true;
        for (uint32_t at = 0; at < file().size; at += SPI_FLASH_SEC_SIZE) {
            const uint32_t size = std::min<uint32_t>(file().size - at, SPI_FLASH_SEC_SIZE);
            esp_partition_read(slot, at, buffer, size);
            if (at == 0) {
                for (size_t i = 0; i < sizeof keptBack; ++i) numbers.slotCannotStart &= buffer[i] == 0xff;
                memcpy(buffer, keptBack, sizeof keptBack);
            }
            mbedtls_sha256_update_ret(&sha, buffer, size);
        }
        unsigned char digest[32];
        mbedtls_sha256_finish_ret(&sha, digest);
        mbedtls_sha256_free(&sha);
        numbers.slotRight = firmware::sha256Hex(digest) == file().sha256;
        free(buffer);
    }
    // The check that end() makes, on the image that runs: only for the stack it takes.
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_pos_t position = {running->address, running->size};
    esp_image_metadata_t metadata;
    numbers.imageRight = esp_image_verify(ESP_IMAGE_VERIFY, &position, &metadata) == ESP_OK;
    numbers.recordAfter = startRecord();
    numbers.checkMs = millis() - started;
}

// After every allocation of the whole firmware while a load runs. Two tasks at once can lose a reading, never invent one.
IRAM_ATTR void look(const void *block, size_t size) {
    if (!looking || size == 0 || xPortInIsrContext() || !spi_flash_cache_enabled()) return;
    if (block == nullptr) {
        refused = refused + 1;
        refusedSize = size;
    }
    if (size > asked) asked = size;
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
bool Thrown::begin(std::size_t size, int command) {
    if (writes || kReal) return Update.begin(size, command);
    held = malloc(SPI_FLASH_SEC_SIZE);
    return held != nullptr;
}

std::size_t Thrown::write(std::uint8_t *bytes, std::size_t size) {
    const uint32_t at = millis();
    if (numbers.opening > 0) {      // the first bytes of a connection
        Numbers::Look &opened = numbers.looks[numbers.opening - 1];
        opened.low = low;
        opened.took = at - numbers.began - opened.at;
        numbers.opening = 0;
        if (numbers.pieces != 0) low = UINT32_MAX;
    }
    if (writes || kReal) {
        for (size_t i = 0; i < size && numbers.bytes + i < sizeof keptBack; ++i) keptBack[numbers.bytes + i] = bytes[i];
        if (Update.write(bytes, size) != size) return 0;
        numbers.written += millis() - at;
    }
    if (numbers.pieces++ == 0) {
        numbers.first = at;
        numbers.lowOpen = low;
        numbers.lowOpenAt = lowAt;
        numbers.askedOpen = asked;
        low = UINT32_MAX;
        asked = 0;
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
    if (cutAt != 0 && numbers.bytes >= cutAt) {
        cutAt = 0;
        cutConnection();
    }
    if (dropAt != 0 && numbers.bytes >= dropAt) {
        dropAt = 0;
        if (dropMs != 0) joinAt = std::max<uint32_t>(1, millis() + dropMs);
        WiFi.disconnect();
    }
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

bool mayOpen(std::size_t free, std::size_t largest, bool may) {
    if (numbers.lookCount < sizeof numbers.looks / sizeof numbers.looks[0]) {
        numbers.looks[numbers.lookCount++] = {millis() - numbers.began, numbers.bytes, uint32_t(free), uint32_t(largest), 0, 0,
                                              may, WiFi.status() == WL_CONNECTED};
        if (may) numbers.opening = numbers.lookCount;
    }
    if (may) {
        if (numbers.pieces != 0) numbers.lowRead = std::min(numbers.lowRead, uint32_t(low));
        low = UINT32_MAX;
    }
    return may;
}

void Thrown::abort() {
    if (writes || kReal) Update.abort();
    free(held);
    held = nullptr;
}

bool Thrown::end(bool rest) {
    if (kReal) {        // the firmware's own end: checks the slot and makes it the one to start
        numbers.stackRead = uxTaskGetStackHighWaterMark(nullptr);
        const uint32_t started = millis();
        const bool done = Update.end(rest);
        numbers.checkMs = millis() - started;
        numbers.recordAfter = startRecord();
        return done;
    }
    if (writes)
        checkSlot();
    else
        abort();
    return !writes || (numbers.slotRight && numbers.slotCannotStart && numbers.recordAfter == numbers.recordBefore);
}
}  // namespace bench

static void offer(firmware::Decision &decision) {
    decision = {};
    decision.shouldUpdate = true;
    decision.targetVersion = file().version;
    decision.artifacts[0].role = "application";
    decision.artifacts[0].url = address;
    decision.artifacts[0].sha256 = file().sha256;
    decision.artifacts[0].sizeBytes = file().size;
    decision.artifactCount = 1;
}

void benchOffer(firmware::Decision &decision) {
    Serial.printf("\nRAD_BENCH_CHECK {\"update\":%s,\"reason\":\"%s\",\"target\":\"%s\",\"free\":%lu,\"largest\":%lu}\n",
                  word(decision.shouldUpdate), decision.reason.c_str(), decision.targetVersion.c_str(),
                  ul(heap_caps_get_free_size(kInternal)), ul(heap_caps_get_largest_free_block(kInternal)));
    if (address[0] != '\0' && !decision.shouldUpdate) offer(decision);
}

void benchBegin(firmware::Decision &decision) {
    loading = true;
    offer(decision);
    numbers = {};
    numbers.began = millis();
    numbers.freeLeast = numbers.largestLeast = numbers.roomLeast = numbers.lowRead = UINT32_MAX;
    numbers.freeBefore = heap_caps_get_free_size(kInternal);
    numbers.largestBefore = heap_caps_get_largest_free_block(kInternal);
    writes = slot != nullptr;
    if (writes || kReal) numbers.recordBefore = startRecord();
    refused = refusedSize = asked = 0;
    low = UINT32_MAX;
    looking = true;
}

void benchHomeRefused() { Serial.print("\nRAD_BENCH_HOME refused\n"); }

static void report() {
    looking = false;
    numbers.ended = millis();
    if (writes) numbers.recordAfter = startRecord();
    const uint32_t lowest = numbers.pieces != 0 ? std::min(numbers.lowRead, uint32_t(low)) : uint32_t(low);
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
                  "\"rooms\":[%lu,%lu,%lu],\"refused\":%lu,\"refused_size\":%lu,\"stack_left\":%u,\"began\":%lu,"
                  "\"ps\":%d,\"rest\":%d,\"priority\":%u,\"floor\":%lu,\"asked\":[%lu,%lu]",
                  n.passed ? "true" : "false", ul(part), ul(n.bytes), ul(file().size), ul((read ? n.first : n.ended) - n.began),
                  ul(n.last - n.first), ul(n.ended - n.began), ul(n.pieces), ul(n.slowest), ul(n.gaps[0]),
                  ul(n.gaps[1]), ul(n.gaps[2]), ul(n.gaps[3]), ul(n.gaps[4]), ul(n.gaps[5]), ul(n.gaps[6]), ul(n.gaps[7]),
                  ul(n.freeBefore), ul(n.largestBefore), ul(read ? n.lowOpen : lowest),
                  ul((read ? n.lowOpenAt : lowAt) - n.began), ul(read ? lowest : 0), ul(read ? n.freeLeast : 0),
                  ul(read ? n.largestLeast : 0), ul(n.rooms), ul(n.rooms ? n.roomLeast : 0), ul(n.roomSmall), ul(refused),
                  ul(refusedSize), unsigned(uxTaskGetStackHighWaterMark(nullptr)), ul(n.began), wifiSleep(),
#if __has_include("IdleBreaks.h")
                  bench::rests ? 1 : 0,
#else
                  -1,
#endif
                  unsigned(uxTaskPriorityGet(nullptr)), ul(bench::floorBytes), ul(read ? n.askedOpen : asked), ul(read ? asked : 0));
    Serial.print(",\"looks\":[");
    for (uint32_t i = 0; i < n.lookCount; ++i)
        Serial.printf("%s[%lu,%lu,%lu,%lu,%d,%d,%lu,%lu]", i ? "," : "", ul(n.looks[i].at), ul(n.looks[i].bytes),
                      ul(n.looks[i].free), ul(n.looks[i].largest), n.looks[i].may, n.looks[i].joined, ul(n.looks[i].low),
                      ul(n.looks[i].took));
    Serial.print("]");
    if (writes)
        Serial.printf(",\"slot\":{\"at\":%lu,\"right\":%s,\"cannot_start\":%s,\"image\":%s,\"write_ms\":%lu,"
                      "\"check_ms\":%lu,\"stack_read\":%lu,\"record\":[%lu,%lu],\"starts\":%lu}",
                      ul(slot->address), word(n.slotRight), word(n.slotCannotStart), word(n.imageRight), ul(n.written),
                      ul(n.checkMs), ul(n.stackRead), ul(n.recordBefore), ul(n.recordAfter),
                      ul(esp_ota_get_boot_partition()->address));
    if (kReal)
        Serial.printf(",\"real\":{\"write_ms\":%lu,\"end_ms\":%lu,\"stack_read\":%lu,\"record\":[%lu,%lu],\"runs\":%lu,"
                      "\"starts\":%lu}",
                      ul(n.written), ul(n.checkMs), ul(n.stackRead), ul(n.recordBefore), ul(n.recordAfter),
                      ul(esp_ota_get_running_partition()->address), ul(esp_ota_get_boot_partition()->address));
    Serial.print("}\n");
    writes = false;
    slot = nullptr;
    cutAt = dropAt = dropMs = 0;
}

BenchUntilHere::~BenchUntilHere() { report(); }

// With a real update the firmware restarts right after this, so nothing would report any more.
void benchPassed() {
    numbers.passed = true;
    if (!kReal) return;
    report();
    Serial.flush();
}

void benchEnd() {
    if (numbers.began == 0) Serial.printf("\nRAD_BENCH_LOAD {\"ok\":false,\"why\":\"no memory for the task\"}\n");
    loading = false;
}

// The Wi-Fi comes back. The console has little stack: one call, no new task.
void benchTick() {
    const uint32_t at = joinAt;
    if (at == 0 || int32_t(millis() - at) < 0) return;
    joinAt = 0;
    const esp_err_t result = esp_wifi_connect();
    Serial.printf("\nRAD_BENCH_JOIN %d\n", int(result));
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
    } else if (strncmp(command, "rest ", 5) == 0) {
        if (!loading) bench::rests = command[5] == '1';
        Serial.printf("\nRAD_BENCH_REST %d\n", bench::rests ? 1 : 0);
        return true;
    } else if (strncmp(command, "floor ", 6) == 0) {
        if (!loading) bench::floorBytes = atoi(command + 6);
        Serial.printf("\nRAD_BENCH_FLOOR %lu\n", ul(bench::floorBytes));
        return true;
    } else if (strncmp(command, "keep ", 5) == 0) {
        if (!loading) bench::keepBytes = atoi(command + 5);
        Serial.printf("\nRAD_BENCH_KEEP %lu\n", ul(bench::keepBytes));
        return true;
    } else if (strncmp(command, "ps ", 3) == 0) {
        const esp_err_t result = esp_wifi_set_ps(command[3] == '1' ? WIFI_PS_MIN_MODEM : WIFI_PS_MAX_MODEM);
        Serial.printf("\nRAD_BENCH_PS %d %d\n", wifiSleep(), int(result));
        return true;
    } else if (strncmp(command, "cut ", 4) == 0) {
        if (!loading) cutAt = atoi(command + 4);
        Serial.printf("\nRAD_BENCH_CUT %lu\n", ul(cutAt));
        return true;
    } else if (strncmp(command, "drop ", 5) == 0) {
        if (!loading) {
            char *rest = nullptr;
            dropAt = strtoul(command + 5, &rest, 10);
            dropMs = strtoul(rest, nullptr, 10) * 1000;
        }
        Serial.printf("\nRAD_BENCH_DROP %lu %lu\n", ul(dropAt), ul(dropMs));
        return true;
    } else if (strncmp(command, "write ", 6) == 0) {
        char *rest = nullptr;
        const uint32_t address = strtoul(command + 6, &rest, 16), size = strtoul(rest, nullptr, 16);
        const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
        const esp_partition_t *running = esp_ota_get_running_partition(), *starts = esp_ota_get_boot_partition();
        const bool may = !kReal && !loading && next != nullptr && running != nullptr && starts == running && next != running &&
                         next->address == address && size >= file().size && size <= next->size;
        if (!loading) slot = may ? next : nullptr;
        Serial.printf("\nRAD_BENCH_SLOT {\"may\":%s,\"at\":%lu,\"room\":%lu,\"runs\":%lu,\"starts\":%lu,\"record\":%lu,"
                      "\"sum\":%lu}\n",
                      word(may), ul(next ? next->address : 0), ul(next ? next->size : 0), ul(running ? running->address : 0),
                      ul(starts ? starts->address : 0), ul(startRecord()), ul(may ? slotSum(next, size) : 0));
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
