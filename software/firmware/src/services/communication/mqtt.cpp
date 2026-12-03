#include "mqtt.h"

#include <Arduino.h>
#include <esp_log.h>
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

void event_connected_handler(void* handler_args, esp_event_base_t base,
                             int32_t event_id, void* event_data) {
    ESP_LOGD("MQTT", "Connected to MQTT broker");
    mqttConnected = true;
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
}

// A TLS handshake briefly needs most of the free internal RAM and CPU0 time,
// both of which drawn-pattern playback depends on. While a pattern plays,
// hold each reconnect in the MQTT task until it ends; an established session
// stays connected. Runs in the MQTT task, which owns the client's API lock
// here: nothing else calls the client while it is disconnected, and TLS jobs,
// homing and OTA end playback before they stop MQTT.
void event_before_connect_handler(void* handler_args, esp_event_base_t base,
                                  int32_t event_id, void* event_data) {
    // The first connection after boot waits for the first pairing-status
    // round. Both start within a second of each other once homing is over,
    // and internal RAM cannot hold the round's 15 KB worker stack and a TLS
    // handshake together. Whichever came first decided the outcome: with the
    // round first MQTT failed to allocate and retried 17 s later; with MQTT
    // first its session split the largest free block and no later round
    // could ever start its worker (both seen on the Test Rig, 2026-12-02).
    // Round first, then MQTT, leaves room for both. Capped, so MQTT still
    // comes up when a round cannot run.
    static bool firstConnection = true;
    if (firstConnection) {
        firstConnection = false;
        const uint32_t start = millis();
        while (!pages::pairingStatusFirstRoundSettled() && millis() - start < 20000)
            vTaskDelay(pdMS_TO_TICKS(100));
        // The worker's stack is returned by the idle task after it exits.
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    if (!streaming::drawnPatternBusy()) return;
    ESP_LOGW("MQTT", "Reconnect deferred while a drawn pattern plays");
    while (streaming::drawnPatternBusy()) vTaskDelay(pdMS_TO_TICKS(250));
}

void initMQTT() {
    delay(2000);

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

    // Initialize and start new client with updated credentials
    ESP_LOGD("MQTT", "Initializing MQTT client");
    mqttClient = esp_mqtt_client_init(&mqtt_cfg);
    // Registered before the client starts: its task raises BEFORE_CONNECT
    // for the first connection as soon as it runs.
    esp_mqtt_client_register_event(mqttClient, MQTT_EVENT_CONNECTED,
                                   event_connected_handler, nullptr);
    esp_mqtt_client_register_event(mqttClient, MQTT_EVENT_DISCONNECTED,
                                   event_disconnected_handler, nullptr);
    esp_mqtt_client_register_event(mqttClient, MQTT_EVENT_BEFORE_CONNECT,
                                   event_before_connect_handler, nullptr);
    ESP_LOGD("MQTT", "Starting MQTT client");
    esp_mqtt_client_start(mqttClient);
    feedbackTimingMilestone(feedback_timing::Milestone::MqttStarted);
    ESP_LOGD("MQTT", "MQTT client started");
}
