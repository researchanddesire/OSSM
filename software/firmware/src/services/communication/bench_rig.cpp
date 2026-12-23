#include "bench_rig.h"

#include <Arduino.h>
#include <atomic>
#include <cstring>
#include <memory>
#include <new>
#include <esp_freertos_hooks.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_netif.h>
#include <esp_spi_flash.h>
#include <lwip/tcpip.h>
#include <lwip/udp.h>
#include <mbedtls/sha256.h>
#include <nvs.h>
#include <NimBLEDevice.h>

#include "FirmwareUpdateRuntime.h"
#include "mqtt.h"
#include "services/encoder.h"
#include "services/motorSafety.h"
#include "utils/alloc_watch.h"
#include "utils/tls_session.hpp"

volatile uint32_t benchRigDeafFrom = 0, benchRigDeafMs = 0;
volatile uint32_t benchRigPressAt = 0;
volatile uint8_t benchRigPress = 0;

// The linker sends these here first (-Wl,--wrap in platformio.ini): the driver
// takes and gives back a block for a received packet, and hands it to the
// network's task and gets it back.
extern "C" {
void *__real_esf_buf_alloc(void *from, uint32_t type, uint32_t length);
void __real_esf_buf_recycle(void *block, uint32_t type);
esp_err_t __real_esp_netif_receive(esp_netif_t *netif, void *buffer, size_t length, void *block);
void __real_esp_netif_free_rx_buffer(void *netif, void *block);
// The driver's own look at what it was started with (libnet80211).
int config_get_wifi_static_rx_buffer_num();
int config_get_wifi_dynamic_rx_buffer_num();
int config_get_wifi_tx_buffer_type();
int config_get_wifi_static_tx_buffer_num();
int config_get_wifi_dynamic_tx_buffer_num();
int config_get_wifi_cache_tx_buffer_num();
int config_is_cache_tx_buf_enabled();
int config_get_wifi_rx_baw();
int config_get_wifi_rx_mgmt_buffer_type();
int config_get_wifi_rx_mgmt_buffer_num();
int config_get_wifi_mgmt_sbuf_num();
int config_get_wifi_ampdu_rx_enable();
int config_get_wifi_ampdu_tx_enable();
int config_get_wifi_amsdu_tx_enable();
// What each core runs at this moment (freertos/tasks.c).
extern void *volatile pxCurrentTCB[];
}

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
constexpr uint16_t kPort = 40123;            // closed on every OSSM
constexpr uint32_t kLateUs = 2000;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

IRAM_ATTR uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }

// The driver's blocks. Kind 7 is taken from the heap, 1,696 B each; kind 8 are
// the small ones of 500 B that exist from the start.
constexpr uint32_t kBlock = 7, kSmall = 8;
struct Pool { int32_t out; int32_t most; uint32_t given, refused; };
Pool pools[2] = {};

// The packets that the network's task has not finished with.
struct Waiting { void *block; uint32_t since; };
constexpr size_t kWaiting = 36;
Waiting waiting[kWaiting] = {};
int32_t waits = 0, waitsMost = 0;
uint32_t longest = 0, frames[2] = {}, bytes = 0, notKept = 0;
constexpr uint32_t kSteps[] = {1000, 2000, 5000, 10000, 20000, 50000};
constexpr size_t kBins = sizeof kSteps / sizeof kSteps[0] + 1;
uint32_t bins[kBins] = {};
volatile uint32_t oldest = 0;                // when the oldest came; 0 = nobody waits

// The least free memory since the last print, and how many of the driver's blocks were out at that moment.
volatile uint32_t low = UINT32_MAX;
uint32_t lowAt = 0;
int32_t lowBlocks = 0;
// The same between two lines of `rig watch`, for a curve.
volatile uint32_t watchLow = UINT32_MAX, watchEvery = 0;
volatile int32_t watchMost = 0;
IRAM_ATTR void lowest(int32_t added) {
    if (!spi_flash_cache_enabled()) return;      // the next line is not in IRAM
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal);
    if (freeBytes < watchLow) watchLow = freeBytes;
    if (freeBytes > low) return;
    portENTER_CRITICAL(&mux);
    if (freeBytes < low || (added != 0 && freeBytes == low)) {
        low = freeBytes;
        lowAt = now();
        lowBlocks = pools[0].out;
    }
    portEXIT_CRITICAL(&mux);
}

// The numbered test packets.
struct Mine { uint32_t run, got, first, last, again; } mine = {};

// Who runs on each core while a packet has waited for longer than 2 ms.
struct Runs { void *task; char name[8]; uint32_t ms[2]; };
constexpr size_t kRuns = 14;
Runs runs[kRuns] = {};
uint32_t runCount = 0, lateMs[2] = {}, flashMs[2] = {}, netState[3] = {};
TaskHandle_t netTask = nullptr;
bool looking = false;
uint32_t beganMs = 0;

IRAM_ATTR void look(int core) {
    const uint32_t since = oldest;
    if (since == 0 || now() - since < kLateUs) return;
    void *const task = pxCurrentTCB[core];
    const bool cached = spi_flash_cache_enabled();
    portENTER_CRITICAL_ISR(&mux);
    lateMs[core]++;
    if (!cached) flashMs[core]++;
    uint32_t i = 0;
    while (i < runCount && runs[i].task != task) ++i;
    if (i == runCount && runCount < kRuns) {
        const char *name = pcTaskGetName(static_cast<TaskHandle_t>(task));
        runs[i].task = task;
        size_t c = 0;
        for (; c + 1 < sizeof runs[i].name && name[c] != '\0'; ++c) runs[i].name[c] = name[c];
        runs[i].name[c] = '\0';
        runCount++;
    }
    if (i < kRuns) runs[i].ms[core]++;
    // The network's task itself: it runs, it is ready and gets no turn, or it waits for something.
    if (core == 0) {
        if (pxCurrentTCB[0] == netTask || pxCurrentTCB[1] == netTask) netState[0]++;
        else if (cached) netState[eTaskGetState(netTask) == eReady ? 1 : 2]++;
    }
    portEXIT_CRITICAL_ISR(&mux);
}
IRAM_ATTR void look0() { look(0); }
IRAM_ATTR void look1() { look(1); }

void seen(const uint8_t *frame, size_t length) {
    // Ethernet 14, IPv4 20, UDP 8, then "RIG", the run and the packet's number.
    if (length < 50 || frame[12] != 8 || frame[13] != 0 || frame[14] != 0x45 || frame[23] != 17 ||
        frame[36] != (kPort >> 8) || frame[37] != (kPort & 255) || memcmp(frame + 42, "RIG", 3) != 0) return;
    const uint32_t run = frame[45];
    const uint32_t number = uint32_t(frame[46]) << 24 | uint32_t(frame[47]) << 16 | uint32_t(frame[48]) << 8 | frame[49];
    if (run != mine.run || mine.got == 0) mine = {run, 0, number, number, 0};
    else if (number <= mine.last) mine.again++;
    if (number > mine.last) mine.last = number;
    mine.got++;
}

void arrived(void *block, size_t length) {
    const uint32_t at = now() | 1;
    portENTER_CRITICAL(&mux);
    frames[length > 500]++;
    bytes += length;
    size_t i = 0;
    while (i < kWaiting && waiting[i].block != nullptr) ++i;
    if (i == kWaiting) notKept++;
    else {
        waiting[i] = {block, at};
        if (++waits > waitsMost) waitsMost = waits;
        if (oldest == 0) oldest = at;
    }
    portEXIT_CRITICAL(&mux);
}

void left(void *block) {
    const uint32_t at = now();
    portENTER_CRITICAL(&mux);
    for (Waiting &entry : waiting) {
        if (entry.block != block) continue;
        const uint32_t took = at - entry.since;
        size_t bin = 0;
        while (bin + 1 < kBins && took >= kSteps[bin]) ++bin;
        bins[bin]++;
        if (took > longest && took < 0x80000000u) longest = took;
        entry = {};
        waits--;
        uint32_t first = 0;
        for (const Waiting &other : waiting)
            if (other.block != nullptr && (first == 0 || int32_t(other.since - first) < 0)) first = other.since;
        oldest = first;
        break;
    }
    portEXIT_CRITICAL(&mux);
}

void sayWifi() {
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"wifi\",\"static_rx\":%d,\"dynamic_rx\":%d,\"tx_type\":%d,\"static_tx\":%d,"
                  "\"dynamic_tx\":%d,\"cache_tx\":%d,\"cache_tx_used\":%d,\"window\":%d,\"mgmt_type\":%d,\"mgmt_rx\":%d,"
                  "\"mgmt_short\":%d,\"ampdu\":[%d,%d],\"amsdu\":%d}\n",
                  config_get_wifi_static_rx_buffer_num(), config_get_wifi_dynamic_rx_buffer_num(),
                  config_get_wifi_tx_buffer_type(), config_get_wifi_static_tx_buffer_num(),
                  config_get_wifi_dynamic_tx_buffer_num(), config_get_wifi_cache_tx_buffer_num(),
                  config_is_cache_tx_buf_enabled() & 1, config_get_wifi_rx_baw(), config_get_wifi_rx_mgmt_buffer_type(),
                  config_get_wifi_rx_mgmt_buffer_num(), config_get_wifi_mgmt_sbuf_num(),
                  config_get_wifi_ampdu_rx_enable(), config_get_wifi_ampdu_tx_enable(), config_get_wifi_amsdu_tx_enable());
}

unsigned long ul(uint32_t value) { return static_cast<unsigned long>(value); }

// What the Bluetooth side knows about other devices lies in flash. Each time it saves something there, it first goes
// through every place of that kind, one after the other, and opens the storage anew for each. Who made it do that:
// 0 something else, 1 news for an app, 2 an app that confirmed an answer, 3 a known device that came back.
struct Saves { uint32_t runs, sum, longest; };
Saves saves[4] = {}, savesOther = {};        // savesOther: anything but the list of what apps have subscribed to
volatile TaskHandle_t saving[4] = {};
struct Because {
    uint8_t what;
    explicit Because(uint8_t why) : what(why) { saving[why] = xTaskGetCurrentTaskHandle(); }
    ~Because() { saving[what] = nullptr; }
};
int save(int (*real)(), bool list) {
    const uint32_t at = now();
    const int rc = real();
    const uint32_t took = now() - at;
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    uint8_t why = 0;
    for (uint8_t i = 1; i < 4; ++i)
        if (saving[i] == self) why = i;
    portENTER_CRITICAL(&mux);
    for (Saves *entry : {&saves[why], list ? nullptr : &savesOther}) {
        if (entry == nullptr) continue;
        entry->runs++;
        entry->sum += took;
        if (took > entry->longest) entry->longest = took;
    }
    portEXIT_CRITICAL(&mux);
    return rc;
}

// How many devices it knows, how many of those are connected, and what was saved since the last time.
void sayStore() {
    int places = 0, known = 0, open = 0;
    ble_store_util_count(BLE_STORE_OBJ_TYPE_CCCD, &places);
    ble_store_util_count(BLE_STORE_OBJ_TYPE_OUR_SEC, &known);
    for (uint16_t handle = 0; handle < 10; ++handle) {
        ble_gap_conn_desc connection = {};
        if (ble_gap_conn_find(handle, &connection) == 0) open += connection.sec_state.bonded ? 101 : 1;
    }
    Saves copy[4], other;
    portENTER_CRITICAL(&mux);
    memcpy(copy, saves, sizeof saves);
    other = savesOther;
    memset(saves, 0, sizeof saves);
    savesOther = {};
    portEXIT_CRITICAL(&mux);
    Serial.printf("RAD_BENCH_RIG {\"event\":\"store\",\"known\":%d,\"places\":%d,\"open\":[%d,%d],\"runs\":[%lu,%lu,%lu,%lu],"
                  "\"us\":[%lu,%lu,%lu,%lu],\"longest\":[%lu,%lu,%lu,%lu],\"other\":[%lu,%lu]}\n",
                  known, places, open % 100, open / 100, ul(copy[0].runs), ul(copy[1].runs), ul(copy[2].runs), ul(copy[3].runs),
                  ul(copy[0].sum), ul(copy[1].sum), ul(copy[2].sum), ul(copy[3].sum), ul(copy[0].longest), ul(copy[1].longest),
                  ul(copy[2].longest), ul(copy[3].longest), ul(other.runs), ul(other.longest));
}

// Goes through that list the way the Bluetooth side does, but only looks: how many places there are taken, and how long it takes.
void sayList() {
    uint32_t found = 0, longest = 0;
    const uint32_t began = now();
    for (int i = 1; i <= MYNEWT_VAL(BLE_STORE_MAX_CCCDS); ++i) {
        char key[16];
        snprintf(key, sizeof key, "cccd_sec_%d", i);
        const uint32_t at = now();
        nvs_handle_t storage;
        size_t size = 0;
        if (nvs_open("nimble_bond", NVS_READONLY, &storage) == ESP_OK) {
            if (nvs_get_blob(storage, key, nullptr, &size) == ESP_OK) found++;
            nvs_close(storage);
        }
        longest = max(longest, now() - at);
    }
    const uint32_t took = now() - began;
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"list\",\"places\":%d,\"taken\":%lu,\"us\":%lu,\"longest\":%lu}\n",
                  int(MYNEWT_VAL(BLE_STORE_MAX_CCCDS)), ul(found), ul(took), ul(longest));
}

// Prints what was counted and begins again. What waits or is out stays counted.
void sayNet() {
    constexpr size_t kLine = 420;
    std::unique_ptr<Runs[]> ran(new (std::nothrow) Runs[kRuns]);
    std::unique_ptr<char[]> line(new (std::nothrow) char[kLine]);
    if (!ran || !line) {
        Serial.printf("\nRAD_BENCH_RIG {\"event\":\"net\",\"no_memory\":true}\n");
        return;
    }
    if (!looking) {
        netTask = xTaskGetHandle("tiT");
        looking = netTask != nullptr &&
                  esp_register_freertos_tick_hook_for_cpu(look0, 0) == ESP_OK &&
                  esp_register_freertos_tick_hook_for_cpu(look1, 1) == ESP_OK;
    }
    const uint32_t at = millis();
    portENTER_CRITICAL(&mux);
    const Pool big = pools[0], small = pools[1];
    const Mine numbered = mine;
    const uint32_t frame[2] = {frames[0], frames[1]}, sum = bytes, most = longest, lost = notKept, since = beganMs;
    const int32_t now0 = waits, most0 = waitsMost;
    uint32_t bin[kBins], late[2] = {lateMs[0], lateMs[1]}, flash[2] = {flashMs[0], flashMs[1]};
    const uint32_t state[3] = {netState[0], netState[1], netState[2]}, count = runCount;
    const uint32_t least = low, leastAgo = (now() - lowAt) / 1000;
    const int32_t leastBlocks = lowBlocks;
    memcpy(bin, bins, sizeof bin);
    memcpy(ran.get(), runs, sizeof runs);
    for (Pool &pool : pools) pool = {pool.out, pool.out, 0, 0};
    memset(bins, 0, sizeof bins);
    memset(runs, 0, sizeof runs);
    frames[0] = frames[1] = bytes = longest = notKept = runCount = 0;
    lateMs[0] = lateMs[1] = flashMs[0] = flashMs[1] = netState[0] = netState[1] = netState[2] = 0;
    waitsMost = waits;
    mine = {};
    beganMs = at;
    portEXIT_CRITICAL(&mux);
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"net\",\"ms\":%lu,\"free\":%u,\"largest\":%u,\"low\":[%ld,%lu,%ld],\"failed\":%lu,"
                  "\"frames\":[%lu,%lu],\"bytes\":%lu,\"blocks\":[%ld,%ld,%lu,%lu],\"small\":[%ld,%ld,%lu,%lu]}\n",
                  ul(at - since), unsigned(heap_caps_get_free_size(kInternal)),
                  unsigned(heap_caps_get_largest_free_block(kInternal)),
                  least == UINT32_MAX ? -1L : long(least), ul(leastAgo), long(leastBlocks),
                  ul(failedAllocations()), ul(frame[0]), ul(frame[1]), ul(sum), long(big.out), long(big.most), ul(big.given),
                  ul(big.refused), long(small.out), long(small.most), ul(small.given), ul(small.refused));
    Serial.printf("RAD_BENCH_RIG {\"event\":\"waits\",\"waiting\":[%ld,%ld],\"not_kept\":%lu,\"longest_us\":%lu,"
                  "\"bins\":[%lu,%lu,%lu,%lu,%lu,%lu,%lu],\"mine\":{\"run\":%lu,\"got\":%lu,\"first\":%lu,\"last\":%lu,\"again\":%lu}}\n",
                  long(now0), long(most0), ul(lost), ul(most), ul(bin[0]), ul(bin[1]), ul(bin[2]), ul(bin[3]), ul(bin[4]),
                  ul(bin[5]), ul(bin[6]), ul(numbered.run), ul(numbered.got), ul(numbered.first), ul(numbered.last),
                  ul(numbered.again));
    sayStore();
    int size = snprintf(line.get(), kLine, "RAD_BENCH_RIG {\"event\":\"late\",\"ms\":[%lu,%lu],\"flash\":[%lu,%lu],"
                        "\"net_task\":[%lu,%lu,%lu],\"ran\":[", ul(late[0]), ul(late[1]), ul(flash[0]), ul(flash[1]),
                        ul(state[0]), ul(state[1]), ul(state[2]));
    for (uint32_t i = 0; i < count && size < int(kLine) - 40; ++i)
        size += snprintf(line.get() + size, kLine - size, "%s[\"%s\",%lu,%lu]", i == 0 ? "" : ",", ran[i].name,
                         ul(ran[i].ms[0]), ul(ran[i].ms[1]));
    size += snprintf(line.get() + size, kLine - size, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line.get()), size);
    line.reset();
    ran.reset();
    // From here on, so that the lines above don't count.
    portENTER_CRITICAL(&mux);
    low = UINT32_MAX;
    portEXIT_CRITICAL(&mux);
    lowest(0);
}

// A port that takes the test packets and throws them away. Closed, lwIP answers every one of them.
udp_pcb *taker = nullptr;
void take(void *, udp_pcb *, pbuf *packet, const ip_addr_t *, u16_t) { pbuf_free(packet); }
void openPort(void *) {
    if (taker == nullptr && (taker = udp_new()) != nullptr) {
        udp_bind(taker, IP_ADDR_ANY, kPort);
        udp_recv(taker, take, nullptr);
    }
}
void closePort(void *) {
    if (taker != nullptr) udp_remove(taker);
    taker = nullptr;
}
// The network's task does nothing for that long, as if others had kept it from running. What arrives has to wait.
void holdNetwork(void *ms) { vTaskDelay(pdMS_TO_TICKS(reinterpret_cast<uintptr_t>(ms))); }

// The OSSM's own firmware message lies at the broker for whoever subscribes. Asked for by the OSSM itself it is a
// message of a few hundred bytes that comes from the broker, and nothing is written there.
std::atomic<int> askId{-1};
std::atomic<uint32_t> ackAt{0}, messageAt{0}, messageBytes{0}, granted{0xFF};
void onSubscribed(void *, esp_event_base_t, int32_t, void *data) {
    const auto event = static_cast<esp_mqtt_event_handle_t>(data);
    if (event->msg_id != askId.load()) return;
    granted = event->data != nullptr && event->data_len > 0 ? static_cast<uint8_t>(event->data[0]) : 0xFE;
    ackAt = now() | 1;
}
void onData(void *, esp_event_base_t, int32_t, void *data) {
    const auto event = static_cast<esp_mqtt_event_handle_t>(data);
    if (event->topic_len < 9 || memcmp(event->topic + event->topic_len - 9, "/firmware", 9) != 0) return;
    messageBytes = event->total_data_len;
    messageAt = now() | 1;
}
void ask() {
    const String topic = mqttTopic() + "/firmware";
    ackAt = messageAt = messageBytes = 0;
    granted = 0xFF;
    const uint32_t at = now();
    askId = mqttClient != nullptr && mqttConnected ? esp_mqtt_client_subscribe(mqttClient, topic.c_str(), 1) : -1;
    const bool sent = askId.load() >= 0;
    while (sent && now() - at < 8000000 && (ackAt == 0 || messageAt == 0)) {
        if (ackAt != 0 && granted == 0x80) break;       // the broker says no
        vTaskDelay(1);
    }
    const uint32_t ack = ackAt, message = messageAt;
    if (sent) esp_mqtt_client_unsubscribe(mqttClient, topic.c_str());
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"ask\",\"sent\":%s,\"granted\":%lu,\"ack_us\":%ld,\"message_us\":%ld,\"bytes\":%lu,"
                  "\"stack_left\":%u}\n", sent ? "true" : "false", ul(granted), ack ? long(ack - at) : -1L,
                  message ? long(message - at) : -1L, ul(messageBytes), unsigned(uxTaskGetStackHighWaterMark(nullptr)));
}

// The released image for the 16 MB OSSM from the public storage, read the way installStreamedArtifact() reads an
// update. It is checked and thrown away: nothing is written anywhere.
// Its address comes over USB, piece by piece: it stands nowhere in here.
char address[220] = "";
std::atomic<bool> loading{false};

// Reads the file as an update does, checks it and throws it away. Nothing is written.
void load(void *) {
    const uint32_t failedBefore = failedAllocations();
    const char *why = "";
    uint32_t total = 0, openMs = 0, tookMs = 0, slowest = 0, low = UINT32_MAX;
    int status = 0;
    std::string sha256;
    {
        TlsSession tls("rig-load");
        if (address[0] == '\0') why = "no address";
        else if (!tls.ok()) why = "low memory";
        else {
            esp_http_client_config_t config = {};
            config.url = address;
            config.method = HTTP_METHOD_GET;
            config.timeout_ms = 60000;
            config.buffer_size = 4096;
            config.crt_bundle_attach = FIRMWARE_CRT_BUNDLE_ATTACH;
            esp_http_client_handle_t client = esp_http_client_init(&config);
            const uint32_t began = millis();
            if (client == nullptr) why = "no client";
            else if (esp_http_client_set_header(client, "Accept-Encoding", "identity") != ESP_OK ||
                     esp_http_client_open(client, 0) != ESP_OK) why = "no connection";
            else {
                esp_http_client_fetch_headers(client);
                status = esp_http_client_get_status_code(client);
                openMs = millis() - began;
                mbedtls_sha256_context sha;
                mbedtls_sha256_init(&sha);
                mbedtls_sha256_starts_ret(&sha, 0);
                unsigned char buffer[4096];
                int read = 0;
                const uint32_t first = millis();
                uint32_t last = first;
                while (status == 200 &&
                       (read = esp_http_client_read(client, reinterpret_cast<char *>(buffer), sizeof buffer)) > 0) {
                    if (total + read > 4u << 20) { why = "too long"; break; }
                    mbedtls_sha256_update_ret(&sha, buffer, read);
                    total += read;
                    const uint32_t at = millis();
                    slowest = max(slowest, at - last);
                    last = at;
                    low = min<uint32_t>(low, heap_caps_get_free_size(kInternal));
                }
                tookMs = millis() - first;
                unsigned char digest[32] = {};
                mbedtls_sha256_finish_ret(&sha, digest);
                mbedtls_sha256_free(&sha);
                if (why[0] == '\0') {
                    if (status != 200) why = "refused";
                    else sha256 = firmware::sha256Hex(digest);
                }
            }
            if (client != nullptr) {
                esp_http_client_close(client);
                esp_http_client_cleanup(client);
            }
        }
    }
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"load\",\"ok\":%s,\"why\":\"%s\",\"status\":%d,\"bytes\":%lu,\"sha\":\"%s\","
                  "\"open_ms\":%lu,\"took_ms\":%lu,\"slowest_ms\":%lu,\"free_least\":%lu,\"failed\":%lu,\"stack_left\":%u}\n",
                  why[0] == '\0' ? "true" : "false", why, status, ul(total), sha256.c_str(), ul(openMs), ul(tookMs),
                  ul(slowest), ul(low), ul(failedAllocations() - failedBefore), unsigned(uxTaskGetStackHighWaterMark(nullptr)));
    loading = false;
    vTaskDelete(nullptr);
}

void startLoad() {
    if (loading.exchange(true)) {
        Serial.printf("\nRAD_BENCH_RIG {\"event\":\"load\",\"ok\":false,\"why\":\"one runs\"}\n");
        return;
    }
    pauseMqttForTls();
    if (xTaskCreatePinnedToCore(load, "installTask", 20 * configMINIMAL_STACK_SIZE, nullptr, 1, nullptr, 0) != pdPASS) {
        resumeMqttAfterTls();
        loading = false;
        Serial.printf("\nRAD_BENCH_RIG {\"event\":\"load\",\"ok\":false,\"why\":\"no task\"}\n");
    }
}

int unused(const char *name) {
    const TaskHandle_t task = xTaskGetHandle(name);
    return task == nullptr ? -1 : int(uxTaskGetStackHighWaterMark(task));
}

void sayMemory() {
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal), seenLow = watchLow, least = min(seenLow, freeBytes);
    const int32_t out = pools[0].out, seenMost = watchMost, most = max(seenMost, out);
    watchLow = UINT32_MAX;
    watchMost = out;
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"mem\",\"at\":%lu,\"free\":%lu,\"low\":%lu,\"out\":%ld,\"most\":%ld}\n",
                  ul(millis()), ul(freeBytes), ul(least), long(out), long(most));
}

void saidYes(const char *what, long value) {
    Serial.printf("\nRAD_BENCH_RIG {\"event\":\"%s\",\"value\":%ld,\"uptime_ms\":%lu}\n", what, value, ul(millis()));
}
}  // namespace

// Every allocation of ESP-IDF 4.4 ends in one of these (malloc, calloc and realloc of newlib included).
extern "C" {
void *__real_heap_caps_malloc(size_t size, uint32_t caps);
void *__real_heap_caps_malloc_default(size_t size);
void *__real_heap_caps_calloc(size_t n, size_t size, uint32_t caps);
void *__real_heap_caps_realloc(void *ptr, size_t size, uint32_t caps);
void *__real_heap_caps_realloc_default(void *ptr, size_t size);
IRAM_ATTR void *__wrap_heap_caps_malloc(size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_malloc(size, caps);
    if (!xPortInIsrContext()) lowest(0);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_malloc_default(size_t size) {
    void *ptr = __real_heap_caps_malloc_default(size);
    if (!xPortInIsrContext()) lowest(0);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_calloc(size_t n, size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_calloc(n, size, caps);
    if (!xPortInIsrContext()) lowest(0);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_realloc(void *old, size_t size, uint32_t caps) {
    void *ptr = __real_heap_caps_realloc(old, size, caps);
    if (!xPortInIsrContext()) lowest(0);
    return ptr;
}
IRAM_ATTR void *__wrap_heap_caps_realloc_default(void *old, size_t size) {
    void *ptr = __real_heap_caps_realloc_default(old, size);
    if (!xPortInIsrContext()) lowest(0);
    return ptr;
}
}

extern "C" {
void *__wrap_esf_buf_alloc(void *from, uint32_t type, uint32_t length) {
    void *block = __real_esf_buf_alloc(from, type, length);
    if (type == kBlock || type == kSmall) {
        portENTER_CRITICAL(&mux);
        Pool &pool = pools[type - kBlock];
        if (block == nullptr) pool.refused++;
        else {
            pool.given++;
            if (++pool.out > pool.most) pool.most = pool.out;
            if (type == kBlock && pool.out > watchMost) watchMost = pool.out;
        }
        portEXIT_CRITICAL(&mux);
        if (block != nullptr && type == kBlock) lowest(1);
    }
    return block;
}
void __wrap_esf_buf_recycle(void *block, uint32_t type) {
    const uint32_t kind = block == nullptr ? 0 : static_cast<const uint8_t *>(block)[26];
    if (kind == kBlock || kind == kSmall) {
        portENTER_CRITICAL(&mux);
        pools[kind - kBlock].out--;
        portEXIT_CRITICAL(&mux);
    }
    __real_esf_buf_recycle(block, type);
}
esp_err_t __wrap_esp_netif_receive(esp_netif_t *netif, void *buffer, size_t length, void *block) {
    if (buffer != nullptr) seen(static_cast<const uint8_t *>(buffer), length);
    if (block != nullptr) arrived(block, length);
    return __real_esp_netif_receive(netif, buffer, length, block);
}
void __wrap_esp_netif_free_rx_buffer(void *netif, void *block) {
    if (block != nullptr) left(block);
    __real_esp_netif_free_rx_buffer(netif, block);
}
}

// The Bluetooth side saves something (ble_store_nvs.c), and what makes it do that (ble_gatts.c).
extern "C" {
#define SAVES(name, list) int __real_##name(void); int __wrap_##name(void) { return save(__real_##name, list); }
SAVES(ble_store_config_persist_cccds, true)
SAVES(ble_store_config_persist_csfcs, false)
SAVES(ble_store_config_persist_our_secs, false)
SAVES(ble_store_config_persist_peer_secs, false)
SAVES(ble_store_config_persist_rpa_recs, false)
SAVES(ble_store_config_persist_local_irk, false)
SAVES(ble_store_persist_peer_records, false)
void __real_ble_gatts_chr_updated(uint16_t handle);
void __wrap_ble_gatts_chr_updated(uint16_t handle) { Because news(1); __real_ble_gatts_chr_updated(handle); }
int __real_ble_gatts_rx_indicate_ack(uint16_t connection, uint16_t handle);
int __wrap_ble_gatts_rx_indicate_ack(uint16_t connection, uint16_t handle) { Because ack(2); return __real_ble_gatts_rx_indicate_ack(connection, handle); }
void __real_ble_gatts_bonding_restored(uint16_t connection);
void __wrap_ble_gatts_bonding_restored(uint16_t connection) { Because back(3); __real_ble_gatts_bonding_restored(connection); }
}

void benchRigPoll() {
    static uint32_t last = 0;
    if (watchEvery == 0 || millis() - last < watchEvery) return;
    last = millis();
    sayMemory();
}

void benchRigRegister(esp_mqtt_client_handle_t client) {
    esp_mqtt_client_register_event(client, MQTT_EVENT_SUBSCRIBED, onSubscribed, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_DATA, onData, nullptr);
}

bool benchRigCommand(const char *command) {
    if (strncmp(command, "rig ", 4) != 0) return false;
    const char *word = command + 4;
    if (strcmp(word, "wifi") == 0) sayWifi();
    else if (strcmp(word, "net") == 0) sayNet();
    else if (strcmp(word, "list") == 0) sayList();
    else if (strcmp(word, "port on") == 0) saidYes("port", tcpip_callback(openPort, nullptr) == ERR_OK ? 1 : -1);
    else if (strcmp(word, "port off") == 0) saidYes("port", tcpip_callback(closePort, nullptr) == ERR_OK ? 0 : -1);
    else if (strncmp(word, "watch ", 6) == 0) {
        const int ms = atoi(word + 6);
        if (ms == 0 || (ms >= 50 && ms <= 5000)) watchEvery = ms;
        saidYes("watch", watchEvery);
    }
    else if (strncmp(word, "hold ", 5) == 0) {
        const int ms = atoi(word + 5);
        const bool given = ms >= 1 && ms <= 200 && tcpip_callback(holdNetwork, reinterpret_cast<void *>(uintptr_t(ms))) == ERR_OK;
        saidYes("hold", given ? ms : -1);
    }
    else if (strcmp(word, "ask") == 0) ask();
    else if (strncmp(word, "from", 4) == 0) {
        if (!loading.load()) {
            if (word[4] == '\0') address[0] = '\0';
            else strlcat(address, word + 5, sizeof address);
        }
        saidYes("from", strlen(address));
    }
    else if (strcmp(word, "load") == 0) startLoad();
    else if (strncmp(word, "press ", 6) == 0) {
        const uint8_t kind = strcmp(word + 6, "click") == 0 ? 1 : strcmp(word + 6, "double") == 0 ? 2
                           : strcmp(word + 6, "long") == 0 ? 3 : 0;
        if (kind != 0 && benchRigPress == 0) {
            benchRigPressAt = static_cast<uint32_t>(esp_timer_get_time() / 1000);
            benchRigPress = kind;
        }
        saidYes("press", kind);
    }
    else if (strncmp(word, "turn ", 5) == 0) {
        encoder.setEncoderValue(encoder.readEncoder() + atoi(word + 5));
        saidYes("turn", encoder.readEncoder());
    }
    else if (strncmp(word, "deaf ", 5) == 0) {
        const int ms = atoi(word + 5);
        if (ms >= 1 && ms <= 2000) {
            benchRigDeafFrom = static_cast<uint32_t>(esp_timer_get_time() / 1000);
            benchRigDeafMs = ms;
        }
        saidYes("deaf", ms);
    }
    else if (strcmp(word, "stacks") == 0) {
        Serial.printf("\nRAD_BENCH_RIG {\"event\":\"stacks\",\"motorSafety\":%d,\"motorSafetyReport\":%d,\"buttonTask\":%d,"
                      "\"tiT\":%d,\"wifi\":%d,\"nimble_host\":%d,\"mqtt_task\":%d,\"serialIdentity\":%d,\"failed\":%lu}\n",
                      unused("motorSafety"), unused("motorSafetyRepo"), unused("buttonTask"), unused("tiT"),
                      unused("wifi"), unused("nimble_host"), unused("mqtt_task"), unused("serialIdentity"),
                      ul(failedAllocations()));
    }
    else return false;
    return true;
}
