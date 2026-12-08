#include "mqtt.h"

#include <Arduino.h>
#include <atomic>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <mutex>
#include <utils/getEfuseMac.h>
#include <utils/random.h>
#include "FirmwareProvenance.h"
#include "constants/Version.h"
#include "ossm/pages/pairing.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/feedbackTiming.h"
#include "services/ossmHealth.h"

// Define the global variables here
bool mqttConnected = false;
esp_mqtt_client_handle_t mqttClient = nullptr;
String sessionId = "";

// certificate
#ifdef VERSIONDEV
static const char* root_ca = nullptr;
#else
static const char* root_ca =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIDjjCCAnagAwIBAgIQAzrx5qcRqaC7KGSxHQn65TANBgkqhkiG9w0BAQsFADBh\n"
    "MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3\n"
    "d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH\n"
    "MjAeFw0xMzA4MDExMjAwMDBaFw0zODAxMTUxMjAwMDBaMGExCzAJBgNVBAYTAlVT\n"
    "MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j\n"
    "b20xIDAeBgNVBAMTF0RpZ2lDZXJ0IEdsb2JhbCBSb290IEcyMIIBIjANBgkqhkiG\n"
    "9w0BAQEFAAOCAQ8AMIIBCgKCAQEAuzfNNNx7a8myaJCtSnX/RrohCgiN9RlUyfuI\n"
    "2/Ou8jqJkTx65qsGGmvPrC3oXgkkRLpimn7Wo6h+4FR1IAWsULecYxpsMNzaHxmx\n"
    "1x7e/dfgy5SDN67sH0NO3Xss0r0upS/kqbitOtSZpLYl6ZtrAGCSYP9PIUkY92eQ\n"
    "q2EGnI/yuum06ZIya7XzV+hdG82MHauVBJVJ8zUtluNJbd134/tJS7SsVQepj5Wz\n"
    "tCO7TG1F8PapspUwtP1MVYwnSlcUfIKdzXOS0xZKBgyMUNGPHgm+F6HmIcr9g+UQ\n"
    "vIOlCsRnKPZzFBQ9RnbDhxSJITRNrw9FDKZJobq7nMWxM4MphQIDAQABo0IwQDAP\n"
    "BgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQUTiJUIBiV\n"
    "5uNu5g/6+rkS7QYXjzkwDQYJKoZIhvcNAQELBQADggEBAGBnKJRvDkhj6zHd6mcY\n"
    "1Yl9PMWLSn/pvtsrF9+wX3N3KjITOYFnQoQj8kVnNeyIv/iPsGEMNKSuIEyExtv4\n"
    "NeF22d+mQrvHRAiGfzZ0JFrabA0UWTW98kndth/Jsw1HKj2ZL7tcu7XUIOGZX1NG\n"
    "Fdtom/DzMNU+MeKNhJ7jitralj41E6Vf8PlwUHBHQRFXGU7Aj64GxJUTFy8bJZ91\n"
    "8rGOmaFvE7FBcf6IKshPECBV1/MUReXgRPTqh5Uykw7+U0b6LJ3/iyK5S9kJRaTe\n"
    "pLiaWN0bfVKfjllDiIGknibVb63dDcY3fe0Dkhvld1927jyNxF1WW6LZZm6zNTfl\n"
    "MrY=\n"
    "-----END CERTIFICATE-----";
#endif

// True from the broker's CONNECT acknowledgement until the session drops or
// the client is stopped. Separate from mqttConnected, which the health
// records read and which a stop has never cleared.
static std::atomic<bool> sessionUp{false};
static std::atomic<bool> initWanted{false};

void event_connected_handler(void* handler_args, esp_event_base_t base,
                             int32_t event_id, void* event_data) {
    ESP_LOGD("MQTT", "Connected to MQTT broker");
    mqttConnected = true;
    sessionUp = true;
    feedbackTimingMilestone(feedback_timing::Milestone::MqttConnected);
    ossmHealthMqttConnected(MQTT_SERVER);
    const auto token = firmware::provenance::currentToken();
    JsonDocument document;
    document["provenanceCapability"] = 1;
    document["provenance"] = token;
    document["provenanceId"] = firmware::provenance::currentTokenId();
    document["imageSha256"] = firmware::provenance::runningImageSha256();
    document["track"] = FIRMWARE_TRACK;
    document["version"] = VERSION;
    document["buildSha"] = FIRMWARE_BUILD_SHA;
    String payload;
    serializeJson(document, payload);
    const String topic = "ossm/" + getMacAddress() + "/firmware";
    esp_mqtt_client_publish(mqttClient, topic.c_str(), payload.c_str(),
                            payload.length(), 1, true);
}

void event_disconnected_handler(void* handler_args, esp_event_base_t base,
                                int32_t event_id, void* event_data) {
    ESP_LOGD("MQTT", "Disconnected from MQTT broker");
    mqttConnected = false;
    sessionUp = false;
}

// The client's task has a 6 KB stack in internal RAM. When a remote connects
// while the OSSM boots, that stack did not fit at the moment MQTT was started
// in 8 of 10 boots on the Test Rig (2026-12-09, "Error create mqtt task"), and
// nothing tried again: MQTT stayed down until the next restart. Starts
// therefore go through here, and one that fails is tried again by a timer.
#ifndef OSSM_MQTT_START_RETRY_MS
#define OSSM_MQTT_START_RETRY_MS 5000
#endif

static std::mutex clientLock;
static int pauseCount = 0;          // clientLock
static bool clientRunning = false;  // clientLock: started and not stopped since
static bool startDue = false;       // clientLock: should run, its task did not fit
static std::atomic<bool> initRunning{false};
static esp_timer_handle_t serviceTimer = nullptr;

static void armService(uint32_t delayMs) {
    if (serviceTimer == nullptr) return;
    esp_timer_stop(serviceTimer);  // an armed timer is simply moved
    esp_timer_start_once(serviceTimer, static_cast<uint64_t>(delayMs) * 1000);
}

static void tryStartLocked() {
    if (mqttClient == nullptr || clientRunning || pauseCount > 0) return;
    if (esp_mqtt_client_start(mqttClient) == ESP_OK) {
        clientRunning = true;
        startDue = false;
        feedbackTimingMilestone(feedback_timing::Milestone::MqttStarted);
        return;
    }
    startDue = true;
    ESP_LOGW("MQTT", "MQTT task did not start (internal free=%u largest=%u); retry in %u ms",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
             (unsigned)OSSM_MQTT_START_RETRY_MS);
    armService(OSSM_MQTT_START_RETRY_MS);
}

// esp_mqtt_client_stop refuses, and stops nothing, when the client's task was
// created a moment ago and has not run yet, and when it cannot build its
// disconnect message. Both pass within a few task switches, so ask again; if
// it still refuses, the client is still running and is recorded as such, so
// the next pause tries again and no second start is made on a live client.
static void stopLocked() {
    for (int attempt = 0; attempt < 5; attempt++) {
        if (attempt > 0) vTaskDelay(pdMS_TO_TICKS(50));
        // May block until the client's task has ended.
        if (esp_mqtt_client_stop(mqttClient) == ESP_OK) {
            clientRunning = false;
            sessionUp = false;
            return;
        }
    }
    ESP_LOGE("MQTT", "MQTT client did not stop for a pause; the next pause tries again");
}

void mqttPause() {
    std::lock_guard<std::mutex> lock(clientLock);
    if (pauseCount++ == 0) startDue = false;
    // Also on a nested pause: an earlier stop may have been refused.
    if (mqttClient != nullptr && clientRunning) stopLocked();
}

bool mqttStartingUp() { return initWanted.load() && !sessionUp.load(); }

void mqttResume() {
    std::lock_guard<std::mutex> lock(clientLock);
    if (pauseCount == 0) return;
    if (--pauseCount > 0) return;
    tryStartLocked();
}

// A TLS handshake briefly needs most of the free internal RAM and CPU0 time,
// both of which drawn-pattern playback depends on. While a pattern plays,
// hold each reconnect in the MQTT task until it ends; an established session
// stays connected. Runs in the MQTT task, which owns the client's API lock
// here: nothing else calls the client while it is disconnected, and TLS jobs,
// homing and OTA end playback before they stop MQTT.
void event_before_connect_handler(void* handler_args, esp_event_base_t base,
                                  int32_t event_id, void* event_data) {
    // The client is created only after the boot's first pairing-status round
    // (requestMqttStart, called from ossm/pages/pairing.cpp): internal RAM
    // cannot hold that round's worker and handshake beside this client. The
    // round's worker stack is returned by the idle task after it exits.
    static bool firstConnection = true;
    if (firstConnection) {
        firstConnection = false;
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    if (!streaming::drawnPatternBusy()) return;
    ESP_LOGW("MQTT", "Reconnect deferred while a drawn pattern plays");
    while (streaming::drawnPatternBusy()) vTaskDelay(pdMS_TO_TICKS(250));
}

bool initMQTT() {
    ESP_LOGD("MQTT", "Initializing MQTT");

    String lwt = "{\"state\": \"disconnected\"}";
    String macAddress = getMacAddress();
    String lwtTopic = "ossm/" + macAddress;

    // this will be used to identify sessions to the
    sessionId = uuid();

    // Create new config with updated credentials
    esp_mqtt_client_config_t mqtt_cfg = {
        .uri = MQTT_SERVER,
        .port = MQTT_PORT,
        .client_id = macAddress.c_str(),
        .username = MQTT_USERNAME,
        .password = MQTT_PASSWORD,
        .lwt_topic = lwtTopic.c_str(),
        .lwt_msg = lwt.c_str(),
        .lwt_qos = 2,
        .lwt_retain = true,
        .keepalive = 15,
        .buffer_size = 1024,
        .cert_pem = root_ca};

    esp_mqtt_client_handle_t client = esp_mqtt_client_init(&mqtt_cfg);
    if (client == nullptr) {
        ESP_LOGW("MQTT", "MQTT client could not be created (internal free=%u largest=%u)",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        return false;
    }
    // Registered before the client starts: its task raises BEFORE_CONNECT
    // for the first connection as soon as it runs.
    esp_mqtt_client_register_event(client, MQTT_EVENT_CONNECTED,
                                   event_connected_handler, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_DISCONNECTED,
                                   event_disconnected_handler, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_BEFORE_CONNECT,
                                   event_before_connect_handler, nullptr);
    std::lock_guard<std::mutex> lock(clientLock);
    mqttClient = client;
    tryStartLocked();  // waits for the last resume when a job holds a pause
    return true;
}

static void mqttInitTask(void*) {
    const bool created = initMQTT();
    ESP_LOGW("MQTT", "MQTT client %s (init task stack left=%u)",
             created ? "created" : "not created; retrying",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    initRunning = false;
    if (!created) armService(OSSM_MQTT_START_RETRY_MS);
    vTaskDelete(nullptr);
}

// esp_timer task: keep this light, and never wait for the client lock (a
// pause can hold it for as long as the client takes to stop).
static void mqttService(void*) {
    if (mqttClient == nullptr) {
        if (!initWanted.load() || initRunning.exchange(true)) return;
        if (xTaskCreatePinnedToCore(mqttInitTask, "mqttInit", 8 * configMINIMAL_STACK_SIZE,
                                    nullptr, 1, nullptr, 0) != pdPASS) {
            initRunning = false;
            ESP_LOGW("MQTT", "MQTT init task did not start; retry in %u ms",
                     (unsigned)OSSM_MQTT_START_RETRY_MS);
            armService(OSSM_MQTT_START_RETRY_MS);
        }
        return;
    }
    std::unique_lock<std::mutex> lock(clientLock, std::try_to_lock);
    if (!lock.owns_lock()) {
        armService(OSSM_MQTT_START_RETRY_MS);
        return;
    }
    if (startDue) tryStartLocked();
}

void requestMqttStart() {
    if (initWanted.exchange(true)) return;
    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = mqttService;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name = "mqttService";
    if (esp_timer_create(&timerArgs, &serviceTimer) != ESP_OK) {
        serviceTimer = nullptr;
        ESP_LOGE("MQTT", "MQTT service: no timer, one attempt now");
        mqttService(nullptr);  // without a timer nothing retries
        return;
    }
    armService(1);
}
