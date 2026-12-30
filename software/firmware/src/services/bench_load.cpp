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
#include <esp_system.h>
#include <esp_log.h>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <mbedtls/sha256.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstring>
#include <string>

#include "FirmwareUpdateRuntime.h"
#include "ossm/state/network.h"
#include "bench_starts.h"
#include "bench_update.h"
#include "utils/update.h"

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

// The offered image.
uint32_t kSize = 0;
std::string kSha256;
uint32_t slotRoom = 0;

// In the RTC's slow memory, which nothing else in here uses, so that it takes nothing from what is measured.
RTC_NOINIT_ATTR char offer[4096];
size_t offered = 0;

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
    uint32_t stackRead, checkMs, recordBefore, recordAfter, written;
    bool slotRight, slotCannotStart, imageRight;
} numbers = {};
void *held = nullptr;
void *blocks[24] = {};

unsigned long ul(uint32_t value) { return value; }
const char *word(bool value) { return value ? "true" : "false"; }

uint32_t cutAt = 0, dropAt = 0;                // bytes of the next load
const esp_partition_t *slot = nullptr;         // the next load writes into it
bool writes = false;                           // this load does
bool real = false;                             // this load is a whole update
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
        for (uint32_t at = 0; at < kSize; at += SPI_FLASH_SEC_SIZE) {
            const uint32_t size = std::min<uint32_t>(kSize - at, SPI_FLASH_SEC_SIZE);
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
        numbers.slotRight = firmware::sha256Hex(digest) == kSha256;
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
    if (real) return Update.begin(size, command);
    if (writes) return size <= slotRoom && Update.begin(size, command);
    held = malloc(SPI_FLASH_SEC_SIZE);
    return held != nullptr;
}

std::size_t Thrown::write(std::uint8_t *bytes, std::size_t size) {
    const uint32_t at = millis();
    if (real) {
        if (Update.write(bytes, size) != size) return 0;
        numbers.written += millis() - at;
    }
    if (writes) {
        for (size_t i = 0; i < size && numbers.bytes + i < sizeof keptBack; ++i) keptBack[numbers.bytes + i] = bytes[i];
        if (Update.write(bytes, size) != size) return 0;
        numbers.written += millis() - at;
    }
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
    if (cutAt != 0 && numbers.bytes >= cutAt) {
        cutAt = 0;
        cutConnection();
    }
    if (dropAt != 0 && numbers.bytes >= dropAt) {
        dropAt = 0;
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

void Thrown::abort() {
    if (writes || real) Update.abort();
    free(held);
    held = nullptr;
}

bool Thrown::end(bool even) {
    if (real) {
        const uint32_t started = millis();
        numbers.stackRead = uxTaskGetStackHighWaterMark(nullptr);
        numbers.slotRight = Update.end(even);
        numbers.checkMs = millis() - started;
        return numbers.slotRight;
    }
    if (writes)
        checkSlot();
    else
        abort();
    return !writes || (numbers.slotRight && numbers.slotCannotStart && numbers.recordAfter == numbers.recordBefore);
}
int readFile(std::uint32_t at, unsigned char *bytes, std::size_t size) {
    return spi_flash_read(fileAt + at, bytes, size) == ESP_OK ? int(size) : -1;
}
}  // namespace bench

void benchBegin(const firmware::Decision &decision) {
    kSize = decision.artifacts[0].sizeBytes;
    kSha256 = decision.artifacts[0].sha256;
    loading = true;
    numbers = {};
    numbers.began = millis();
    numbers.freeLeast = numbers.largestLeast = numbers.roomLeast = UINT32_MAX;
    numbers.freeBefore = heap_caps_get_free_size(kInternal);
    numbers.largestBefore = heap_caps_get_largest_free_block(kInternal);
    real = bench::fileAt != 0;
    bench::fileSize = kSize;
    writes = !real && slot != nullptr;
    if (writes || real) numbers.recordBefore = startRecord();
    refused = refusedSize = 0;
    low = UINT32_MAX;
    looking = true;
}

void benchPassed() { numbers.passed = true; }
void benchHomeRefused() {
    benchHomeAsked();
    Serial.print("\nRAD_BENCH_HOME refused\n");
}

static void tellLoad() {
    looking = false;
    numbers.ended = millis();
    if (writes || real) numbers.recordAfter = startRecord();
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
                  "\"rooms\":[%lu,%lu,%lu],\"refused\":%lu,\"refused_size\":%lu,\"stack_left\":%u,\"began\":%lu,"
                  "\"ps\":%d,\"rest\":%d,\"priority\":%u,\"floor\":%lu",
                  n.passed ? "true" : "false", ul(part), ul(n.bytes), ul(kSize), ul((read ? n.first : n.ended) - n.began),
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
                  unsigned(uxTaskPriorityGet(nullptr)), ul(bench::floorBytes));
    if (writes)
        Serial.printf(",\"slot\":{\"at\":%lu,\"right\":%s,\"cannot_start\":%s,\"image\":%s,\"write_ms\":%lu,"
                      "\"check_ms\":%lu,\"stack_read\":%lu,\"record\":[%lu,%lu],\"starts\":%lu}",
                      ul(slot->address), word(n.slotRight), word(n.slotCannotStart), word(n.imageRight), ul(n.written),
                      ul(n.checkMs), ul(n.stackRead), ul(n.recordBefore), ul(n.recordAfter),
                      ul(esp_ota_get_boot_partition()->address));
    if (real)
        Serial.printf(",\"real\":{\"done\":%s,\"write_ms\":%lu,\"end_ms\":%lu,\"stack_read\":%lu,\"record\":[%lu,%lu],"
                      "\"runs\":%lu,\"starts\":%lu}",
                      word(n.slotRight), ul(n.written), ul(n.checkMs), ul(n.stackRead), ul(n.recordBefore), ul(n.recordAfter),
                      ul(esp_ota_get_running_partition()->address), ul(esp_ota_get_boot_partition()->address));
    Serial.print("}\n");
    writes = real = false;
    slot = nullptr;
    bench::fileAt = 0;
    cutAt = dropAt = 0;
}

BenchUntilHere::~BenchUntilHere() { tellLoad(); }

void benchRestarts() {
    if (!real) return;
    tellLoad();
    ESP_LOGW("BENCH", "Verified firmware installed; restarting");
    Serial.flush();
    esp_restart();
}

// What the loader knows about a slot: 0 new, 1 started for the first time, 2 good, 3 bad, 4 given up, -1 nothing.
static int slotState(const esp_partition_t *part) {
    esp_ota_img_states_t state;
    return part != nullptr && esp_ota_get_state_partition(part, &state) == ESP_OK ? int(state) : -1;
}

static void tellStarts() {
    const esp_partition_t *runs = esp_ota_get_running_partition(), *starts = esp_ota_get_boot_partition();
    const esp_partition_t *other = esp_ota_get_next_update_partition(nullptr);
    Serial.printf("\nRAD_BENCH_STARTS {\"runs\":%lu,\"starts\":%lu,\"state\":%d,\"other\":%lu,\"other_state\":%d,\"record\":%lu,"
                  "\"reset\":%d,\"up_ms\":%lu,\"pending\":%s,\"token\":%s}\n",
                  ul(runs ? runs->address : 0), ul(starts ? starts->address : 0), slotState(runs), ul(other ? other->address : 0),
                  slotState(other), ul(startRecord()), int(esp_reset_reason()), ul(millis()),
                  word(!firmware::provenance::readStored("pending").empty()), word(!firmware::provenance::currentToken().empty()));
}

static void armReal(uint32_t address) {
    const esp_partition_t *runs = esp_ota_get_running_partition(), *starts = esp_ota_get_boot_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    const bool may = !loading && address != 0 && next != nullptr && runs != nullptr && starts != nullptr &&
                     starts->address == runs->address && next->address != runs->address && address % SPI_FLASH_SEC_SIZE == 0;
    if (!loading) bench::fileAt = may ? address : 0;
    Serial.printf("\nRAD_BENCH_REAL {\"may\":%s,\"file\":%lu,\"at\":%lu,\"runs\":%lu,\"starts\":%lu,\"record\":%lu}\n", word(may),
                  ul(bench::fileAt), ul(next ? next->address : 0), ul(runs ? runs->address : 0), ul(starts ? starts->address : 0),
                  ul(startRecord()));
}

bool benchEnd() {
    loading = false;
    return numbers.passed;
}

// The check. `low` is read twice: while the connection is open, and while the signature is checked.
namespace {
struct Check {
    uint32_t began, half, freeBefore, largestBefore, lowOpen, stackOpen, freeHalf, largestHalf, slotBefore, recordBefore;
    std::string pending;
} checked;

uint32_t slotHead() {
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    return next == nullptr ? 0 : slotSum(next, 0x10000);
}
}  // namespace

void bench::answer(String &response) {
    if (offered == 0) return;
    response = String();
    response.concat(offer, offered);
}

void benchCheckBegin() {
    checked = {};
    checked.pending = firmware::provenance::readStored("pending");
    checked.slotBefore = slotHead();
    checked.recordBefore = startRecord();
    checked.began = millis();
    checked.freeBefore = heap_caps_get_free_size(kInternal);
    checked.largestBefore = heap_caps_get_largest_free_block(kInternal);
    refused = refusedSize = 0;
    low = UINT32_MAX;
    looking = true;
}

void benchCheckHalf() {
    checked.half = millis();
    checked.lowOpen = low;
    checked.stackOpen = uxTaskGetStackHighWaterMark(nullptr);
    checked.freeHalf = heap_caps_get_free_size(kInternal);
    checked.largestHalf = heap_caps_get_largest_free_block(kInternal);
    low = UINT32_MAX;
}

void benchCheckEnd() {
    looking = false;
    const uint32_t ended = millis(), lowest = low;
    const unsigned stack = uxTaskGetStackHighWaterMark(nullptr);
    const std::string pending = firmware::provenance::readStored("pending");
    // Only a check that accepts an offer stores its token. The setting goes back to what it was.
    const bool kept = pending == checked.pending;
    if (!kept) {
        if (checked.pending.empty()) {
            Preferences preferences;
            if (preferences.begin("fw-prov", false)) preferences.remove("pending");
            preferences.end();
        } else {
            firmware::provenance::writeStored("pending", checked.pending);
        }
    }
    const bool back = firmware::provenance::readStored("pending") == checked.pending;
    const Check &c = checked;
    const bool half = c.half != 0;
    Serial.printf("\nRAD_BENCH_CHECK {\"error\":\"%s\",\"version\":\"%s\",\"offer\":%u,\"open_ms\":%lu,\"sign_ms\":%lu,"
                  "\"before\":[%lu,%lu],\"low_open\":%lu,\"half\":[%lu,%lu],\"low_sign\":%lu,\"stack_open\":%lu,"
                  "\"stack_left\":%u,\"refused\":%lu,\"refused_size\":%lu,\"stored\":%s,\"put_back\":%s,"
                  "\"slot_same\":%s,\"record_same\":%s}\n",
                  networkStatus.error.c_str(), networkStatus.targetVersion.c_str(), unsigned(offered),
                  ul((half ? c.half : ended) - c.began), ul(half ? ended - c.half : 0), ul(c.freeBefore), ul(c.largestBefore),
                  ul(half ? c.lowOpen : lowest), ul(c.freeHalf), ul(c.largestHalf), ul(half ? lowest : 0), ul(c.stackOpen), stack,
                  ul(refused), ul(refusedSize), word(!kept), word(back), word(slotHead() == c.slotBefore),
                  word(startRecord() == c.recordBefore));
    checked = {};
}

// The setup page. The OSSM asks itself, over its own network's address: no other device is needed.
namespace {
char portalPath[24];
bool portalPost = false, portalSave = false;
std::atomic<bool> asking{false};

void quote(std::string &out, const uint8_t *text, size_t size) {
    static constexpr char kDigits[] = "0123456789ABCDEF";
    for (size_t i = 0; i < size && text[i] != 0; ++i) {
        if (isalnum(text[i])) {
            out.push_back(char(text[i]));
        } else {
            out.push_back('%');
            out.push_back(kDigits[text[i] >> 4]);
            out.push_back(kDigits[text[i] & 15]);
        }
    }
}

std::string portalRequest() {
    std::string body, kind = "application/x-www-form-urlencoded";
    if (portalSave) {
        wifi_config_t known = {};
        esp_wifi_get_config(WIFI_IF_STA, &known);
        body = "s=";
        quote(body, known.sta.ssid, sizeof known.sta.ssid);
        body += "&p=";
        quote(body, known.sta.password, sizeof known.sta.password);
    } else if (portalPost) {
        kind = "multipart/form-data; boundary=bench";
        body = "--bench\r\nContent-Disposition: form-data; name=\"update\"; filename=\"a.bin\"\r\n"
               "Content-Type: application/octet-stream\r\n\r\nnot a program\r\n--bench--\r\n";
    }
    const bool post = portalSave || portalPost;
    std::string text = std::string(post ? "POST " : "GET ") + (portalSave ? "/wifisave" : portalPath) +
                       " HTTP/1.1\r\nHost: " + WiFi.softAPIP().toString().c_str() + "\r\nConnection: close\r\n";
    if (post) text += "Content-Type: " + kind + "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n";
    return text + "\r\n" + body;
}

void askPortal(void *) {
    const uint32_t started = millis();
    int status = 0;
    uint32_t bytes = 0;
    std::string leads;              // where the page's buttons lead
    const int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_port = htons(80);
    to.sin_addr.s_addr = uint32_t(WiFi.softAPIP());
    const timeval limit = {20, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &limit, sizeof limit);
    bool sent = fd >= 0 && connect(fd, reinterpret_cast<sockaddr *>(&to), sizeof to) == 0;
    if (sent) {
        const std::string text = portalRequest();
        sent = send(fd, text.data(), text.size(), 0) == int(text.size());
    }
    if (sent) {
        static constexpr char kButton[] = "action='";
        char piece[256];
        size_t match = 0;
        bool inside = false;
        for (int got; (got = recv(fd, piece, sizeof piece, 0)) > 0; bytes += got) {
            if (bytes == 0 && got > 12) status = atoi(std::string(piece + 9, 3).c_str());
            for (int i = 0; i < got; ++i) {
                if (inside) {
                    inside = piece[i] != '\'';
                    if (leads.size() < 80) leads.push_back(inside ? piece[i] : ' ');
                } else if (piece[i] == kButton[match]) {
                    if (kButton[++match] == 0) inside = true, match = 0;
                } else {
                    match = piece[i] == kButton[0];
                }
            }
        }
    }
    if (fd >= 0) close(fd);
    Serial.printf("\nRAD_BENCH_PORTAL {\"path\":\"%s\",\"post\":%s,\"sent\":%s,\"status\":%d,\"bytes\":%lu,\"ms\":%lu,"
                  "\"leads\":\"%s\"}\n",
                  portalSave ? "/wifisave" : portalPath, word(portalPost || portalSave), word(sent), status, ul(bytes),
                  ul(millis() - started), leads.c_str());
    asking = false;
    vTaskDelete(nullptr);
}

bool portalCommand(const char *what) {
    const bool save = strcmp(what, "save") == 0, post = strncmp(what, "POST ", 5) == 0;
    if (!save && !post && strncmp(what, "GET ", 4) != 0) return false;
    if ((WiFi.getMode() & WIFI_MODE_AP) == 0 || asking.exchange(true)) {
        Serial.printf("\nRAD_BENCH_PORTAL {\"sent\":false,\"why\":\"no setup page is open\"}\n");
        return true;
    }
    portalSave = save;
    portalPost = post;
    if (!save) strlcpy(portalPath, strchr(what, ' ') + 1, sizeof portalPath);
    if (xTaskCreatePinnedToCore(askPortal, "benchPortal", 4096, nullptr, 1, nullptr, 0) != pdPASS) asking = false;
    return true;
}
}  // namespace

void benchPortalEnds() {
    Serial.printf("\nRAD_BENCH_PORTAL_ENDS {\"stack_left\":%u,\"online\":%s,\"free\":%lu,\"largest\":%lu}\n",
                  unsigned(uxTaskGetStackHighWaterMark(nullptr)), word(WiFi.status() == WL_CONNECTED),
                  ul(heap_caps_get_free_size(kInternal)), ul(heap_caps_get_largest_free_block(kInternal)));
}

void __attribute__((weak)) benchWifiAway() {}

bool benchLoadCommand(const char *command) {
    if (strcmp(command, "away") == 0) {
        benchWifiAway();
        Serial.printf("\nRAD_BENCH_AWAY\n");
        return true;
    }
    if (strncmp(command, "real ", 5) == 0) {
        armReal(strtoul(command + 5, nullptr, 16));
        return true;
    } else if (strcmp(command, "starts") == 0) {
        tellStarts();
        return true;
    } else if (strcmp(command, "offline") == 0) {
        bench::offline = true;
        Serial.printf("\nRAD_BENCH_OFFLINE\n");
        return true;
    }
    if (strcmp(command, "o") == 0) {
        offered = 0;
        return true;
    } else if (strncmp(command, "o ", 2) == 0) {
        const size_t more = strlen(command + 2);
        if (offered + more < sizeof offer) {
            memcpy(offer + offered, command + 2, more);
            offered += more;
        }
        return true;
    } else if (strcmp(command, "oo") == 0) {
        Serial.printf("\nRAD_BENCH_OFFER %u %lu\n", unsigned(offered),
                      ul(esp_rom_crc32_le(0, reinterpret_cast<const uint8_t *>(offer), offered)));
        return true;
    } else if (strncmp(command, "portal ", 7) == 0) {
        return portalCommand(command + 7);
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
        if (!loading) dropAt = atoi(command + 5);
        Serial.printf("\nRAD_BENCH_DROP %lu\n", ul(dropAt));
        return true;
    } else if (strncmp(command, "write ", 6) == 0) {
        char *rest = nullptr;
        const uint32_t address = strtoul(command + 6, &rest, 16), size = strtoul(rest, nullptr, 16);
        const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
        const esp_partition_t *running = esp_ota_get_running_partition(), *starts = esp_ota_get_boot_partition();
        const bool may = !loading && next != nullptr && running != nullptr && starts == running && next != running &&
                         next->address == address && size <= next->size;
        if (!loading) slot = may ? next : nullptr;
        slotRoom = may ? size : 0;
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
    }
    return false;
}
