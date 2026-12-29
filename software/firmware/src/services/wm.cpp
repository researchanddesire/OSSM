#include "wm.h"

#include <ArduinoJson.h>
#include <Preferences.h>
#include "WiFi.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include <atomic>
#include <esp_timer.h>

#include "services/setup_join.h"
#include "services/setup_portal.h"
#include "wifi_keeper.h"
#include "wifi_window.h"

WiFiManager wm;
Preferences wifiPrefs;

// Asks the station to connect again when nobody else does (wifi_keeper.h).
namespace {
constexpr uint32_t keeperTickMs = 10000;
constexpr uint32_t keeperFirstWaitMs = 30000;
constexpr uint32_t keeperLongestWaitMs = 300000;

std::atomic<uint32_t> lastStationEventMs{0};
std::atomic<bool> attemptRunning{false};
std::atomic<bool> retryRunning{false};
std::atomic<bool> credentialsChanged{false};
wifi_keeper::Keeper keeper(keeperFirstWaitMs, keeperLongestWaitMs);

// Asked by the keeper's timer and by the Bluetooth host task.
portMUX_TYPE offlineMux = portMUX_INITIALIZER_UNLOCKED;
wifi_window::OfflineWait offlineWait;

// On a short task of its own: the tick runs on the esp_timer task, which has
// no stack to spare for the Wi-Fi calls.
void wifiRetryTask(void*) {
    wifi_config_t stored = {};
    // Only a plain station with stored credentials: the setup portal runs an
    // access point of its own and is left alone.
    // Not one that is associated and waiting for its address either: the
    // address client asks again by itself, and a new association would only
    // start that wait over.
    wifi_ap_record_t accessPoint = {};
    if (WiFi.getMode() == WIFI_MODE_STA && WiFi.status() != WL_CONNECTED && !attemptRunning.load() &&
        esp_wifi_get_config(WIFI_IF_STA, &stored) == ESP_OK && stored.sta.ssid[0] != 0 &&
        esp_wifi_sta_get_ap_info(&accessPoint) != ESP_OK) {
        lastStationEventMs = millis();
        WiFi.disconnect();
        WiFi.begin();
        ESP_LOGW("WM", "Wi-Fi was not being retried: asked to connect again (task stack left=%u)",
                 (unsigned)uxTaskGetStackHighWaterMark(nullptr));
    }
    retryRunning = false;
    vTaskDelete(nullptr);
}

void keeperTick(void*) {
    wifiCountsAsOffline();  // sees the last moment with Wi-Fi
    if (credentialsChanged.exchange(false)) keeper.fresh();
    if (!keeper.due(WiFi.status() == WL_CONNECTED, attemptRunning.load(), lastStationEventMs.load(),
                    millis()))
        return;
    if (retryRunning.exchange(true)) return;
    if (xTaskCreate(wifiRetryTask, "wifiRetry", 4 * configMINIMAL_STACK_SIZE, nullptr, 1, nullptr) !=
        pdPASS) {
        retryRunning = false;
    }
}

void startKeeper() {
    WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t) { lastStationEventMs = millis(); },
                 ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
    static esp_timer_handle_t timer = nullptr;
    esp_timer_create_args_t args = {};
    args.callback = &keeperTick;
    args.name = "wifiKeeper";
    if (timer == nullptr && esp_timer_create(&args, &timer) == ESP_OK) {
        esp_timer_start_periodic(timer, static_cast<uint64_t>(keeperTickMs) * 1000);
    }
}
}  // namespace

// How much internal RAM the Wi-Fi driver may take. The Arduino core can start
// it with numbers of its own or with those of our sdkconfig files. Its own let
// 32 received packets wait, 1,696 B each: 54 KB, while a drawing leaves about
// 19 KB free. On the Test Rig (2026-12-24, rad-app#3746) test packets took all
// 32 during a drawing: 2.4 KB were left, and 13 requests for memory failed.
// WiFi.useStaticBuffers(true) takes ours; in spite of its name it makes no
// buffer static. At the limit the driver drops the next packet, as if it had
// been lost on the air: TCP (the broker, the dashboard, an update) sends it
// again, a broadcast stays lost. Six hold the full window of a TCP connection
// (5,760 B, four packets) and two more. ESP-IDF allows no fewer, see the last
// check below. With eight, nine requests still failed in a drawing at 2 Mbit/s
// of test packets; with six none did, and messages, new app connections and
// the reading of a file took as long as before.
//
// Every number that this call decides is checked here: CMake can keep an older
// sdkconfig, and a wrong number shows only once the memory runs out.
static_assert(CONFIG_ESP32_WIFI_DYNAMIC_RX_BUFFER_NUM == 6,
              "The Wi-Fi driver must not keep more than 6 received packets (sdkconfig.defaults)");
static_assert(CONFIG_ESP32_WIFI_STATIC_RX_BUFFER_NUM == 4,
              "The Wi-Fi driver must keep its 4 fixed receive buffers (sdkconfig.defaults)");
static_assert(CONFIG_ESP32_WIFI_TX_BUFFER_TYPE == 1 && WIFI_STATIC_TX_BUFFER_NUM == 0 &&
              WIFI_DYNAMIC_TX_BUFFER_NUM == 32,
              "The Wi-Fi driver must take memory for sent packets only while it needs it (sdkconfig.defaults)");
// The access point may send this many packets before it waits for an answer.
// They have to fit into both kinds of receive buffer (the fixed ones count
// twice, ESP-IDF's "Wi-Fi Buffer Configure").
static_assert(WIFI_DEFAULT_RX_BA_WIN == 6 && WIFI_DEFAULT_RX_BA_WIN <= CONFIG_ESP32_WIFI_DYNAMIC_RX_BUFFER_NUM &&
              WIFI_DEFAULT_RX_BA_WIN <= 2 * CONFIG_ESP32_WIFI_STATIC_RX_BUFFER_NUM,
              "The Wi-Fi receive window must fit into the receive buffers (sdkconfig.defaults)");

static std::atomic<bool> setupExit{false};

// Answers nothing: it only sees that Exit was chosen, because WiFiManager
// reports Exit and the time limit alike.
class SetupExitWatcher : public RequestHandler {
   public:
    bool canHandle(HTTPMethod, String uri) override {
        if (uri == "/exit") setupExit = true;
        return false;
    }
};

// WiFiManager calls this for every setup page it opens, before it registers
// its own routes. The web server answers a request with the first handler that
// matches it, upload callbacks included, so these win. The server deletes its
// handlers when the page closes.
static void prepareSetupRoutes() {
    setupExit = false;
    wm.server->addHandler(new SetupExitWatcher());
    for (const char *route : setup_portal::REFUSED_ROUTES) {
        wm.server->on(
            route, HTTP_ANY,
            []() {
                wm.server->sendHeader("Connection", "close");
                wm.server->send(404, "text/plain", "Not available");
            },
            []() {});
    }
    wm.server->on(setup_portal::SAVE_ROUTE, HTTP_ANY, setup_join::answerSave);
}

void initWM() {
    WiFi.useStaticBuffers(true);
    esp_wifi_set_ps(WIFI_PS_MAX_MODEM);

    const char *menu[setup_portal::MENU_SIZE];
    for (std::size_t i = 0; i < setup_portal::MENU_SIZE; ++i)
        menu[i] = setup_portal::MENU[i];
    wm.setMenu(menu, setup_portal::MENU_SIZE);
    wm.setShowInfoUpdate(false);
    wm.setShowInfoErase(false);
    wm.setWebServerCallback(prepareSetupRoutes);

#if defined(WIFI_SSID) && defined(WIFI_PASSWORD)
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
#else
    WiFi.begin();
#endif
    lastStationEventMs = millis();
    restartOfflineWait();
    startKeeper();
    setup_join::begin();

    ESP_LOGI("WM", "WiFi initialization complete, status: %d", WiFi.status());
}

bool setWiFiCredentials(const String& ssid, const String& password) {
    // Open preferences in read/write mode
    if (!wifiPrefs.begin("wifi", false)) {
        ESP_LOGE("WM", "Failed to open preferences for writing");
        return false;
    }

    // Save credentials to NVS
    wifiPrefs.putString("ssid", ssid);
    wifiPrefs.putString("password", password);
    wifiPrefs.end();
    credentialsChanged = true;

    ESP_LOGI("WM", "WiFi credentials saved to NVS");
    return true;
}

static std::atomic<bool> benchAway{false};
void benchWifiAway() { benchAway = true; }

bool wifiCountsAsOffline() {
    const bool connected = WiFi.status() == WL_CONNECTED;
    if (connected) benchAway = false;
    if (benchAway) return true;
    portENTER_CRITICAL(&offlineMux);
    const bool offline = offlineWait.offline(connected, millis());
    portEXIT_CRITICAL(&offlineMux);
    return offline;
}

void restartOfflineWait() {
    portENTER_CRITICAL(&offlineMux);
    offlineWait.begin(millis());
    portEXIT_CRITICAL(&offlineMux);
}

bool wifiJoinRunning() { return attemptRunning || setup_join::running(); }

void lookForOwnNetwork() {
    wifi_config_t stored = {};
    if (WiFi.status() == WL_CONNECTED || attemptRunning ||
        esp_wifi_get_config(WIFI_IF_STA, &stored) != ESP_OK || stored.sta.ssid[0] == 0) {
        return;
    }
    credentialsChanged = true;
    lastStationEventMs = millis();
    WiFi.begin();
}

bool setupExitChosen() { return setupExit; }

bool connectWiFi() {
    // Read credentials from NVS
    if (!wifiPrefs.begin("wifi", true)) {
        ESP_LOGE("WM", "Failed to open preferences for reading");
        return false;
    }

    String ssid = wifiPrefs.getString("ssid", "");
    String password = wifiPrefs.getString("password", "");
    wifiPrefs.end();

    if (ssid.length() == 0) {
        ESP_LOGW("WM", "No SSID found in NVS");
        return false;
    }

    ESP_LOGI("WM", "Attempting to connect to WiFi: %s", ssid.c_str());

    // The keeper stays out of an attempt that is running, and counts its
    // wait from the attempt's end.
    struct Attempt {
        Attempt() { attemptRunning = true; }
        ~Attempt() {
            lastStationEventMs = millis();
            attemptRunning = false;
        }
    } attempt;

    // Disconnect if already connected
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect();
        delay(100);
    }

    // Begin connection
    WiFi.begin(ssid.c_str(), password.c_str());

    // Wait for connection (timeout after 10 seconds)
    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 20) {
        delay(500);
        attempts++;
        ESP_LOGD("WM", "Connecting... attempt %d/20", attempts);
    }

    if (WiFi.status() == WL_CONNECTED) {
        ESP_LOGI("WM", "Connected to WiFi. IP: %s", WiFi.localIP().toString().c_str());
        return true;
    } else {
        ESP_LOGW("WM", "Failed to connect to WiFi. Status: %d", WiFi.status());
        return false;
    }
}

#if defined(RAD_HIL_VARIANT)
void wifiLeaveForTest() {
    // Reason 8 (ASSOC_LEAVE): the core takes it for a wish and does not
    // connect again. The credentials stay stored.
    const esp_err_t result = esp_wifi_disconnect();
    Serial.printf("RAD_WIFI leave result=%d\n", static_cast<int>(result));
}
#endif

// Read over Bluetooth (wifi.hpp). Setup needs only whether the station is
// connected; the network's name, the address and the signal stay on the
// machine.
String getWiFiStatus() {
    JsonDocument doc;
    doc["connected"] = WiFi.status() == WL_CONNECTED;

    String output;
    serializeJson(doc, output);
    return output;
}
