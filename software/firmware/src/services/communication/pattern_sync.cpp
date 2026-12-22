#include "pattern_sync.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <mbedtls/md.h>
#include <mbedtls/platform_util.h>
#include <mbedtls/sha256.h>
#include <memory>
#include <mutex>
#include <new>

#include "mqtt.h"
#include "ossm/state/state.h"
#include "ossm/streaming/dashboard_save.h"
#include "ossm/streaming/saved_pattern.h"
#include "pattern_link.h"
#include "services/deviceIdentity.h"
#include "utils/getEfuseMac.h"

namespace {
using namespace pattern_link;

// A message is worked on only with this much internal RAM free: its text, the
// parsed message, the pattern, the saved patterns while one is written, and the
// worker's own stack. Otherwise the OSSM asks for it again later.
constexpr size_t minFree = 24 * 1024;
constexpr size_t minLargestBlock = 8 * 1024;
constexpr uint32_t workerStack = 6144;

struct Text {
    std::unique_ptr<char[]> data;
    size_t length = 0;
    int slot = -1;
};

// A leaf lock: whoever holds it takes no other one. In particular it is never
// held while publishing, because a publish that fails raises DISCONNECTED on
// the publisher's own task.
std::mutex syncLock;
Exchange exchange;                  // syncLock
Text queued;                        // syncLock: complete, not looked at yet
Refused refused[patternSlotCount];  // syncLock
bool working = false;               // syncLock: the worker task exists
int subscriptionId = 0;             // syncLock
int reportId = 0;                   // syncLock: the report the broker still has to confirm
int confirmedId = 0;                // syncLock: the last message it confirmed

// Used by the client's task alone.
Text arriving;
size_t arrived = 0;

bool roomForWork() {
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    return heap_caps_get_free_size(internal) >= minFree &&
           heap_caps_get_largest_free_block(internal) >= minLargestBlock;
}

// The dashboard signs with the hash of the secret this OSSM signs in with.
bool signedByDashboard(JsonObjectConst message, int slot) {
    uint8_t key[signatureChars / 2], expected[signatureChars / 2];
    const String secret = deviceSecret();
    if (secret.isEmpty() ||
        mbedtls_sha256_ret(reinterpret_cast<const uint8_t *>(secret.c_str()), secret.length(), key, 0) != 0)
        return false;
    const String mac = getMacAddress();
    mbedtls_md_context_t hmac;
    mbedtls_md_init(&hmac);
    bool computed = mbedtls_md_setup(&hmac, mbedtls_md_info_from_type(MBEDTLS_MD_SHA256), 1) == 0 &&
                    mbedtls_md_hmac_starts(&hmac, key, sizeof(key)) == 0;
    const bool complete = computed && signedText(message, mac.c_str(), unsigned(slot), [&](const char *data, size_t length) {
        computed = computed && mbedtls_md_hmac_update(&hmac, reinterpret_cast<const uint8_t *>(data), length) == 0;
    });
    computed = complete && computed && mbedtls_md_hmac_finish(&hmac, expected) == 0;
    mbedtls_md_free(&hmac);
    mbedtls_platform_zeroize(key, sizeof(key));
    return computed && signatureMatches(message, expected);
}

// What came of a message. `Later`: this OSSM could not look at it now.
enum class Outcome : uint8_t { Stored, Unchanged, Refused, NotInMenu, Later };

Outcome storeMessage(Text text, uint32_t &revision, Refusal &why) {
    std::unique_ptr<Message> message(new (std::nothrow) Message);
    if (!message) return Outcome::Later;
    {
        JsonDocument document;
        const auto error = deserializeJson(document, static_cast<const char *>(text.data.get()), text.length);
        text.data.reset();
        if (error == DeserializationError::NoMemory) return Outcome::Later;
        const auto fields = document.as<JsonObjectConst>();
        revision = fields["rev"].as<uint32_t>();
        bool outOfMemory = false;
        if (error || fields.isNull()) why = Refusal::Format;
        else if (!signedByDashboard(fields, text.slot)) why = Refusal::Signature;
        else why = readMessage(fields, *message, outOfMemory);
        if (outOfMemory) return Outcome::Later;
    }
    if (why != Refusal::None) return Outcome::Refused;

    bool written = false;
    streaming::DashboardSave asked{message->revision, message->over};
    if (stateMachine)
        stateMachine->process_event(streaming::SavePattern{message->pattern, written, text.slot, message->name,
                                                           message->nameLength, message->effects, &asked});
    switch (asked.verdict) {
        case Verdict::NotAsked: return Outcome::NotInMenu;
        case Verdict::Same:
        case Verdict::Old: return Outcome::Unchanged;
        case Verdict::Taken: why = Refusal::Taken; return Outcome::Refused;
        case Verdict::Store: break;
    }
    if (written) return Outcome::Stored;
    why = Refusal::Storage;
    return Outcome::Refused;
}

void handleMessage(Text text) {
    const int slot = text.slot;
    uint32_t revision = 0;
    Refusal why = Refusal::None;
    const Outcome outcome = storeMessage(std::move(text), revision, why);
    static constexpr const char *names[] = {"stored", "nothing new", "refused", "not in the menu", "no memory now"};
    ESP_LOGW("PATTERNS", "Pattern from the dashboard for slot %d, version %lu: %s%s%s", slot + 1,
             static_cast<unsigned long>(revision), names[size_t(outcome)], why == Refusal::None ? "" : ", ",
             refusalName(why));
    std::lock_guard<std::mutex> lock(syncLock);
    if (outcome == Outcome::Later) {
        exchange.reportLater(millis());
        return;
    }
    refused[slot] = {};
    if (outcome == Outcome::Refused) refused[slot] = {revision, why};
    exchange.reportSoon(millis());
}

void sendReport() {
    String payload;
    {
        LinkRecord links[patternSlotCount];
        const auto catalog = streaming::getPatternLinks(links);
        Refused refusedNow[patternSlotCount];
        {
            std::lock_guard<std::mutex> lock(syncLock);
            std::copy(std::begin(refused), std::end(refused), refusedNow);
        }
        JsonDocument report;
        writeReport(report, catalog, links, refusedNow);
        if (!report.overflowed()) serializeJson(report, payload);
    }
    int id = -1;
    if (!payload.isEmpty()) {
        {
            std::lock_guard<std::mutex> lock(syncLock);
            exchange.reportSent();
            reportId = confirmedId = 0;
        }
        id = mqttPublishOwn("/patterns", payload);
    }
    std::lock_guard<std::mutex> lock(syncLock);
    if (id < 0) {
        exchange.reportLater(millis());
        return;
    }
    // The broker's answer may have been quicker than this line.
    if (confirmedId == id) exchange.reportConfirmed();
    else reportId = id;
}

bool workOnce() {
    Text text;
    {
        std::lock_guard<std::mutex> lock(syncLock);
        if (queued.data) {
            text = std::move(queued);
        } else if (!exchange.takeReport(millis())) {
            working = false;
            return false;
        }
    }
    if (text.data) handleMessage(std::move(text));
    else sendReport();
    return true;
}

void workerTask(void *) {
    while (workOnce()) {}
    ESP_LOGI("PATTERNS", "Pattern sync idle (task stack left=%u)", (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    vTaskDelete(nullptr);
}

// Call with syncLock held.
bool startWorkerLocked() {
    if (!working)
        working = xTaskCreatePinnedToCore(workerTask, "patternSync", workerStack, nullptr, 1, nullptr, 0) == pdPASS;
    return working;
}

void onConnected(esp_mqtt_client_handle_t client) {
    arriving = {};
    {
        std::lock_guard<std::mutex> lock(syncLock);
        subscriptionId = reportId = 0;
        if (!exchange.connected(mqttOwnSession(), millis())) return;
    }
    const String topic = mqttTopic() + "/patterns/+";
    const int id = esp_mqtt_client_subscribe(client, topic.c_str(), 1);
    std::lock_guard<std::mutex> lock(syncLock);
    subscriptionId = id;
}

void onSubscribed(const esp_mqtt_event_t &event) {
    const bool granted = event.data && event.data_len > 0 && uint8_t(event.data[0]) < 0x80;
    {
        std::lock_guard<std::mutex> lock(syncLock);
        if (event.msg_id != subscriptionId) return;
        exchange.subscribed(granted, millis());
    }
    static bool said = false;
    if (!granted && !said) {
        said = true;
        ESP_LOGW("PATTERNS", "The broker does not hand this OSSM patterns from the dashboard");
    }
}

// The first part of a message names the topic, and the later ones do not.
void beginMessage(const esp_mqtt_event_t &event) {
    arriving = {};
    arrived = 0;
    const int slot = slotOfTopic(event.topic, size_t(event.topic_len), mqttTopic().c_str());
    if (slot < 0) return;
    const size_t length = size_t(event.total_data_len);
    if (event.total_data_len <= 0 || length > maxMessageBytes) {
        ESP_LOGW("PATTERNS", "Message for slot %d ignored: %d bytes", slot + 1, event.total_data_len);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(syncLock);
        const uint32_t now = millis();
        // The next report asks for it again.
        if (!exchange.inMenu(now) || queued.data) {
            exchange.reportSoon(now);
            return;
        }
        if (!roomForWork()) {
            exchange.reportLater(now);
            return;
        }
    }
    arriving.data.reset(new (std::nothrow) char[length]);
    arriving.length = length;
    arriving.slot = slot;
}

void onData(const esp_mqtt_event_t &event) {
    if (event.current_data_offset == 0) beginMessage(event);
    if (!arriving.data) return;
    if (size_t(event.current_data_offset) != arrived || event.data_len < 0 ||
        size_t(event.data_len) > arriving.length - arrived) {
        arriving = {};
        return;
    }
    memcpy(arriving.data.get() + arrived, event.data, size_t(event.data_len));
    arrived += size_t(event.data_len);
    if (arrived < arriving.length) return;
    std::lock_guard<std::mutex> lock(syncLock);
    queued = std::move(arriving);
    if (startWorkerLocked()) return;
    queued = {};
    exchange.reportLater(millis());
}

void onMqttEvent(void *, esp_event_base_t, int32_t id, void *data) {
    const auto &event = *static_cast<esp_mqtt_event_handle_t>(data);
    if (id == MQTT_EVENT_CONNECTED) return onConnected(event.client);
    if (id == MQTT_EVENT_SUBSCRIBED) return onSubscribed(event);
    if (id == MQTT_EVENT_DATA) return onData(event);
    std::lock_guard<std::mutex> lock(syncLock);
    if (id == MQTT_EVENT_DISCONNECTED) {
        exchange.disconnected(millis());
    } else if (id == MQTT_EVENT_PUBLISHED) {
        confirmedId = event.msg_id;
        if (reportId && event.msg_id == reportId) exchange.reportConfirmed();
    }
}
}  // namespace

void patternSyncRegister(esp_mqtt_client_handle_t client) {
    for (const auto event : {MQTT_EVENT_CONNECTED, MQTT_EVENT_SUBSCRIBED, MQTT_EVENT_DATA, MQTT_EVENT_PUBLISHED,
                             MQTT_EVENT_DISCONNECTED})
        esp_mqtt_client_register_event(client, event, onMqttEvent, nullptr);
}

void patternSyncMenuProgress() {
    const uint32_t now = millis();
    std::lock_guard<std::mutex> lock(syncLock);
    exchange.menu(now);
    if (working || !exchange.reportDue(now) || !mqttOwnSession()) return;
    if (!roomForWork() || !startWorkerLocked()) exchange.reportLater(now);
}

void patternSyncSlotsChanged() {
    std::lock_guard<std::mutex> lock(syncLock);
    exchange.reportSoon(millis());
}
