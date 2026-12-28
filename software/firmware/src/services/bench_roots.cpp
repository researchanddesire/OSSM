#include "bench_roots.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_spi_flash.h>
#include <esp_timer.h>
#include <esp_tls.h>

#include <atomic>
#include <cstring>

#include "TlsGroups.h"
#include "services/communication/mqtt.h"

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
std::atomic<int> trust{3};
std::atomic<bool> held{false};       // the broker's client is paused by this file
std::atomic<TaskHandle_t> client{nullptr};
esp_timer_handle_t holdTimer = nullptr;
volatile bool looking = false;
volatile uint32_t low = UINT32_MAX, refused = 0;
uint32_t beganMs = 0, freeBefore = 0, largestBefore = 0;

constexpr char kToday[] =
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
    "-----END CERTIFICATE-----\n";
constexpr char kTwo[] =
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
    "-----END CERTIFICATE-----\n"
    "-----BEGIN CERTIFICATE-----\n"
    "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\n"
    "-----END CERTIFICATE-----\n";

IRAM_ATTR void look(const void *block, size_t size) {
    if (!looking || size == 0 || xPortInIsrContext() || !spi_flash_cache_enabled()) return;
    if (block == nullptr) refused = refused + 1;
    const uint32_t freeBytes = heap_caps_get_free_size(kInternal);
    if (freeBytes < low) low = freeBytes;
}

void begins() {
    freeBefore = heap_caps_get_free_size(kInternal);
    largestBefore = heap_caps_get_largest_free_block(kInternal);
    low = UINT32_MAX;
    refused = 0;
    beganMs = millis();
    looking = true;
}

bool report(const char *what, bool up, const esp_mqtt_error_codes_t *error) {
    if (!looking) return false;
    looking = false;
    const uint32_t took = millis() - beganMs;
    Serial.printf("\n%s {\"trust\":%d,\"up\":%s,\"ms\":%lu,\"before\":[%lu,%lu],\"low\":%lu,\"cost\":%lu,\"refused\":%lu,"
                  "\"stack_left\":%u,\"free\":%u", what, trust.load(), up ? "true" : "false", (unsigned long)took,
                  (unsigned long)freeBefore, (unsigned long)largestBefore, (unsigned long)low,
                  (unsigned long)(freeBefore - low), (unsigned long)refused, unsigned(uxTaskGetStackHighWaterMark(nullptr)),
                  unsigned(heap_caps_get_free_size(kInternal)));
    if (error != nullptr)
        Serial.printf(",\"type\":%d,\"tls\":\"%s\",\"mbedtls\":\"-0x%04x\",\"flags\":%d,\"code\":%d", int(error->error_type),
                      esp_err_to_name(error->esp_tls_last_esp_err), unsigned(-error->esp_tls_stack_err),
                      error->esp_tls_cert_verify_flags, int(error->connect_return_code));
    Serial.print("}\n");
    return true;
}

// One connection and no more: the firmware would try a lost one again every 10 s.
void holdTask(void *) {
    const TaskHandle_t task = client.exchange(nullptr);
    const unsigned left = task == nullptr ? 0 : unsigned(uxTaskGetStackHighWaterMark(task));   // with the message sent and answered
    mqttPause();
    held = true;
    Serial.printf("\nRAD_BENCH_HELD {\"stack_left\":%u,\"free\":%u}\n", left, unsigned(heap_caps_get_free_size(kInternal)));
    vTaskDelete(nullptr);
}

void hold(void *) {
    if (xTaskCreatePinnedToCore(holdTask, "benchHold", 4096, nullptr, 1, nullptr, 0) != pdPASS)
        esp_timer_start_once(holdTimer, 300 * 1000);
}

void holdIn(uint32_t ms) {
    if (holdTimer == nullptr) {
        esp_timer_create_args_t args = {};
        args.callback = hold;
        args.name = "benchHold";
        esp_timer_create(&args, &holdTimer);
    }
    esp_timer_start_once(holdTimer, uint64_t(ms) * 1000);
}

// The page answers the client's hello with HTTP: a certificate that was accepted shows as a session that got no MQTT answer.
esp_mqtt_client_handle_t demo = nullptr;
std::atomic<bool> demoEnds{false};

void onDemo(void *, esp_event_base_t, int32_t id, void *data) {
    if (id == MQTT_EVENT_BEFORE_CONNECT) begins();
    if (id == MQTT_EVENT_ERROR) report("RAD_BENCH_DEMO", false, static_cast<esp_mqtt_event_handle_t>(data)->error_handle);
    if (id == MQTT_EVENT_CONNECTED) report("RAD_BENCH_DEMO", true, nullptr);
    if (id == MQTT_EVENT_DISCONNECTED) {
        report("RAD_BENCH_DEMO", false, nullptr);
        demoEnds = true;
    }
}

void demoTask(void *which) {
    static const char *const kPages[] = {"mqtts://digicert-tls-rsa4096-root-g5.chain-demos.digicert.com",
                                         "mqtts://digicert-tls-ecc-p384-root-g5.chain-demos.digicert.com",
                                         "mqtts://good.gtsr4.demosite.pki.goog"};
    esp_mqtt_client_config_t config = {};
    config.uri = kPages[int(which) - 1];
    config.port = 443;
    config.client_id = "test";
    config.disable_auto_reconnect = true;
    config.buffer_size = 1024;
    config.reconnect_timeout_ms = 1000;
    benchTrust(config);
    demoEnds = false;
    demo = esp_mqtt_client_init(&config);
    if (demo != nullptr) {
        esp_mqtt_client_register_event(demo, MQTT_EVENT_ANY, onDemo, nullptr);
        if (esp_mqtt_client_start(demo) == ESP_OK)
            for (int i = 0; i < 400 && !demoEnds; ++i) vTaskDelay(pdMS_TO_TICKS(100));
        esp_mqtt_client_stop(demo);
        esp_mqtt_client_destroy(demo);
        demo = nullptr;
    }
    looking = false;
    Serial.printf("\nRAD_BENCH_DEMO_END %d\n", demoEnds.load() ? 1 : 0);
    vTaskDelete(nullptr);
}

void brokerTask(void *) {
    benchNewClient();
    mqttResume();
    vTaskDelete(nullptr);
}
}  // namespace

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

void benchTrust(esp_mqtt_client_config_t &config) {
    const int way = trust;
    config.cert_pem = way == 0 ? kToday : way == 1 ? kTwo : nullptr;
    config.crt_bundle_attach =
        way < 2 ? nullptr : way == 2 ? esp_crt_bundle_attach : firmware::tls::attachBundleFastGroups;
}

void benchHomeRefused() { Serial.print("\nRAD_BENCH_HOME refused\n"); }
void benchBrokerBegins() {
    client = xTaskGetCurrentTaskHandle();
    begins();
}
void benchBrokerUp() {
    if (report("RAD_BENCH_BROKER", true, nullptr)) holdIn(2000);   // the connect's own message gets its answer first
}
void benchBrokerFailed(esp_mqtt_event_handle_t event) {
    if (report("RAD_BENCH_BROKER", false, event == nullptr ? nullptr : event->error_handle)) holdIn(100);
}

bool benchRootsCommand(const char *command) {
    if (strncmp(command, "trust ", 6) == 0) {
        if (command[6] >= '0' && command[6] <= '3') trust = command[6] - '0';
        Serial.printf("\nRAD_BENCH_TRUST %d\n", trust.load());
        return true;
    }
    if (strcmp(command, "broker") == 0) {
        const bool ok = demo == nullptr && held.exchange(false) &&
                        xTaskCreatePinnedToCore(brokerTask, "benchBroker", 4096, nullptr, 1, nullptr, 0) == pdPASS;
        Serial.printf("\nRAD_BENCH_AGAIN %d\n", ok ? 1 : 0);
        return true;
    }
    if (strncmp(command, "demo ", 5) == 0 && command[5] >= '1' && command[5] <= '3') {
        const bool ok = demo == nullptr && held.load() &&
                        xTaskCreatePinnedToCore(demoTask, "benchDemo", 4096, reinterpret_cast<void *>(command[5] - '0'), 1, nullptr, 0) == pdPASS;
        Serial.printf("\nRAD_BENCH_AGAIN %d\n", ok ? 1 : 0);
        return true;
    }
    return false;
}
