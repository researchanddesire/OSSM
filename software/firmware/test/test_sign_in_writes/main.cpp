// What the dashboard answers is written to flash only while the OSSM rests: a
// write holds up both cores. The real page and sign-in (ossm/pages/pairing.cpp)
// and the real identity (services/deviceIdentity.cpp) run here in simulated
// time; the dashboard, the screen and the broker are stand-ins.

#define ARDUINOJSON_ENABLE_ARDUINO_STRING 1
#include <Arduino.h>
#include <ArduinoJson.h>
#undef abs
#undef round
#undef min
#undef max
#include <unity.h>

#include <functional>
#include <map>
#include <mutex>
#include <new>
#include <string>
#include <utility>
#include <vector>

#include "Preferences.h"

std::map<std::string, std::string> Preferences::stored;
int Preferences::writes = 0;

// ---------------------------------------------------------------------------
// The OSSM around it
// ---------------------------------------------------------------------------
namespace fake {
std::string page;     // the state it is in
uint32_t nowMs = 0;
void (*timer)(void *) = nullptr;
uint32_t timerAtMs = 0;  // 0: not armed
bool loginAtMqttStart = false;
int mqttStarts = 0;
std::vector<std::string> requests;                     // the bodies the dashboard got
std::function<std::string(const std::string &)> dashboard;  // its answer to a path
}  // namespace fake

uint32_t simulatedMillis() { return fake::nowMs; }
#define millis simulatedMillis
#define vTaskDelay(ms) (void)(fake::nowMs += (ms))
#define vTaskDelete(task) (void)(task)
#define pdMS_TO_TICKS(ms) (ms)
#define pdPASS 1
#define pdTRUE 1
#define configMINIMAL_STACK_SIZE 768
#define uxTaskGetStackHighWaterMark(task) 0
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) (void)(mux)
#define portEXIT_CRITICAL(mux) (void)(mux)
#define xSemaphoreTake(mutex, wait) 0
#define xSemaphoreGive(mutex) ((void)0)
// A task runs to its end where it is created.
int xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int, void *, int) {
    task(nullptr);
    return pdPASS;
}

#include "esp_timer.h"
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *timer) {
    fake::timer = args->callback;
    *timer = &fake::timer;
    return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t, uint64_t us) {
    fake::timerAtMs = fake::nowMs + us / 1000;
    return ESP_OK;
}
#include "esp_system.h"
void esp_fill_random(void *bytes, size_t size) { memset(bytes, 0x5a, size); }

// ossm/OSSM.h, services/stepper.h
#define OSSM_SOFTWARE_OSSM_H
#include "boost/sml.hpp"
struct PairingEnded {
    uint32_t window;
    bool paired;
};
struct {
    template <char... Name>
    bool is(const boost::sml::front::state<boost::sml::aux::string<char, Name...>> &) const {
        return fake::page == std::string{Name...};
    }
    void process_event(const PairingEnded &) { fake::page = "menu.idle"; }
} machine, *stateMachine = &machine;
struct OSSM {
    static void writeStateName(String &state) { state = fake::page.c_str(); }
};
#define SOFTWARE_STEPPER_H
struct {
    bool runs = false;
    bool isRunning() const { return runs; }
} rod, *stepper = &rod;

#define OSSM_HEADERBAR_H
#define OSSM_VERSION_H
#define OSSM_SOFTWARE_EVENTS_H
#define OSSM_STATE_STATE_H
#define OSSM_SOFTWARE_DISPLAY_H
#define VERSION "0.0.0"
#define RAD_SERVER "https://example.test"
#include "ui.h"
bool showHeaderIcons = true;
void *displayMutex = nullptr;
struct {
    u8g2_t *getU8g2() { return nullptr; }
} display;
uint32_t claimScreen() { return 0; }
bool ownsScreen(uint32_t) { return false; }
bool beginPage() { return false; }
void endPage() {}
void flushDisplay() {}

#include "ossm/pages/wifi.h"
void pages::noteSetupPageOpened() {}
#include "ossm/session_reporter.h"
uint32_t reportSeconds = 0;
void session_reporter::setSeconds(uint32_t seconds) { reportSeconds = seconds; }
#include "ossm/state/network.h"
NetworkStatus networkStatus;
#include "ossm/streaming/drawn_pattern.h"
bool streaming::drawnPatternBusy() { return false; }
#include "services/communication/pattern_sync.h"
void patternSyncSlotsChanged() {}
#include "services/communication/rad_ble.h"
bool bluetoothUpdateRunning() { return false; }
#include "services/feedbackTiming.h"
void feedbackTimingMilestone(feedback_timing::Milestone) {}
#include "services/motorSafety.h"
bool motorHomingSessionActive() { return fake::page.rfind("homing", 0) == 0; }
#include "utils/alloc_watch.h"
uint32_t failedAllocations() { return 0; }
#include "utils/firmware_md5.h"
const String &sketchMd5() {
    static const String md5 = "0123456789abcdef0123456789abcdef";
    return md5;
}
#include "FirmwareProvenance.h"
namespace firmware::provenance {
std::string currentToken() { return ""; }
std::string currentTokenId() { return ""; }
std::string currentImageSha256() { return ""; }
}  // namespace firmware::provenance

#include "services/deviceIdentity.cpp"

// services/communication/mqtt.h
#define LOCKBOX_MQTT_H
void requestMqttStart() {
    ++fake::mqttStarts;
    BrokerLogin login;
    fake::loginAtMqttStart = storedBrokerLogin(login);
}
bool mqttStartingUp() { return false; }

// utils/tls_session.hpp and utils/https_client.hpp
#define OSSM_UTILS_TLS_SESSION_HPP
#define OSSM_TLS_MIN_LARGEST_BLOCK (8 * 1024)
#define OSSM_TLS_MIN_FREE_BACKGROUND (43 * 1024)
#define OSSM_TLS_MIN_FREE_IN_WORKER (42 * 1024)
#define OSSM_TLS_MIN_FREE_PAIRING_PAGE (37 * 1024)
bool mqttPausedForTls() { return false; }
void pauseMqttForTls() {}
void resumeMqttAfterTls() {}
struct TlsSession {
    explicit TlsSession(const char *, bool = true, size_t = 0) {}
    bool ok() const { return true; }
};
#define OSSM_UTILS_HTTPS_CLIENT_HPP
using HttpsHeaders = std::vector<std::pair<const char *, String>>;
struct HttpsRequest {
    String url, body;
    uint32_t timeoutMs = 0;
    const HttpsHeaders *headers = nullptr;
    bool (*keepWaiting)(void *) = nullptr;
    void *context = nullptr;
};
struct HttpsAnswer {
    int status = 0;
    String body, error;
    bool lost = false;
};
struct HttpsJsonClient {
    bool open = false;
    bool connected() const { return open; }
    void close() { open = false; }
    bool post(const HttpsRequest &request, HttpsAnswer &answer) {
        open = true;
        fake::requests.push_back(request.body.c_str());
        fake::nowMs += 1000;
        answer.body = fake::dashboard(std::string(request.url.c_str()).substr(strlen(RAD_SERVER))).c_str();
        answer.status = 200;
        return true;
    }
};

// The stand-in for String has no isEmpty().
#define isEmpty() length() == 0
#include "ossm/pages/pairing.cpp"
#undef isEmpty

namespace {

constexpr const char *ownLogin = "ossm-01234567-89ab-cdef-0123-456789abcdef";
constexpr const char *ownPassword = "a-password-of-the-ossm";
const std::string owned = std::string(R"({"isPaired":true,"sessionReportSeconds":30,"mqtt":{"username":")") + ownLogin +
                          R"(","password":")" + ownPassword + R"("}})";
const std::string ownSecret(broker_identity::kSecretChars, 's');

// The OSSM starts, with what NVS holds, and has homed.
void switchOn() {
    new (&pages::ownerMemory) pairing_session::OwnerMemory();
    pages::pageAnswered = false;
    pages::signInSchedule = {};
    pages::signInTimer = nullptr;
    loaded = secretFailed = false;
    secret[0] = '\0';
    login = {};
    reportSeconds = 0;
    networkStatus = {};
    fake::nowMs += 60000;
    fake::timerAtMs = 0;
    fake::mqttStarts = 0;
    fake::loginAtMqttStart = false;
    fake::requests.clear();
    fake::page = "menu.idle";
    rod.runs = false;
    pages::loadStoredPairing();
    pages::startSignIn();
    Preferences::writes = 0;
}

// The button's task passes 40 times a second.
void pass(uint32_t ms) {
    for (const uint32_t until = fake::nowMs + ms; fake::nowMs < until; fake::nowMs += 25) {
        if (fake::timerAtMs != 0 && fake::nowMs >= fake::timerAtMs) {
            fake::timerAtMs = 0;
            fake::timer(nullptr);
        }
        pages::storeAtRest();
    }
}

const char *held(const char *key) {
    const auto found = Preferences::stored.find(key);
    return found == Preferences::stored.end() ? "nothing" : found->second.c_str();
}

void everythingIsStored() {
    TEST_ASSERT_EQUAL_STRING("1", held("pairing/paired"));
    TEST_ASSERT_EQUAL_STRING("30", held("pairing/reportSeconds"));
    TEST_ASSERT_EQUAL_STRING((std::string(ownLogin) + ":" + ownPassword).c_str(), held("identity/broker"));
    const int once = Preferences::writes;
    pass(1000);
    TEST_ASSERT_EQUAL(once, Preferences::writes);
}

}  // namespace

void setUp() {
    Preferences::stored = {{"identity/secret", ownSecret}};
    fake::dashboard = [](const std::string &) { return owned; };
}
void tearDown() {}

// At rest nothing waits: MQTT starts with the login that has just come.
void test_the_first_sign_in_is_stored_before_mqtt_starts() {
    switchOn();
    pass(5000);
    TEST_ASSERT_EQUAL(1, fake::requests.size());
    TEST_ASSERT_EQUAL(1, fake::mqttStarts);
    TEST_ASSERT_TRUE(fake::loginAtMqttStart);
    everythingIsStored();
    // The next start hears the same and has nothing to write.
    switchOn();
    TEST_ASSERT_TRUE(pages::isOssmPaired());
    TEST_ASSERT_EQUAL(30, reportSeconds);
    pass(5000);
    TEST_ASSERT_EQUAL(1, fake::requests.size());
    TEST_ASSERT_EQUAL(0, Preferences::writes);
}

// The sign-in was on its way when somebody opened a mode.
void test_an_answer_in_a_mode_waits_for_rest() {
    for (const char *busy : {"simplePenetration.idle", "strokeEngine.idle", "streaming.idle", "homing.forward",
                             "beltTension.idle", "update.installing"}) {
        setUp();
        switchOn();
        fake::dashboard = [busy](const std::string &) {
            fake::page = busy;
            rod.runs = true;
            return owned;
        };
        pass(60000);
        TEST_ASSERT_EQUAL_MESSAGE(1, fake::requests.size(), busy);
        TEST_ASSERT_EQUAL_MESSAGE(0, Preferences::writes, busy);
        // The answer counts all the same.
        TEST_ASSERT_TRUE(pages::isOssmPaired());
        TEST_ASSERT_EQUAL(30, reportSeconds);

        // The mode has ended, the rod still runs out.
        fake::page = "menu.idle";
        pass(1000);
        TEST_ASSERT_EQUAL_MESSAGE(0, Preferences::writes, busy);
        rod.runs = false;
        pass(25);
        everythingIsStored();
        TEST_ASSERT_NOT_EQUAL(0, brokerLoginGeneration());
    }
}

// A new OSSM keeps its secret before it sends it. In a mode it does neither.
void test_a_new_ossm_makes_its_secret_at_rest() {
    Preferences::stored.clear();
    switchOn();
    fake::page = "strokeEngine.idle";
    rod.runs = true;
    pass(120000);
    TEST_ASSERT_EQUAL(0, fake::requests.size());
    TEST_ASSERT_EQUAL(0, Preferences::writes);
    TEST_ASSERT_EQUAL(1, fake::mqttStarts);  // it doesn't wait for ever

    fake::page = "menu.idle";
    rod.runs = false;
    pass(120000);
    TEST_ASSERT_EQUAL(1, fake::requests.size());
    TEST_ASSERT_EQUAL(broker_identity::kSecretChars, strlen(held("identity/secret")));
    TEST_ASSERT_NOT_NULL(strstr(fake::requests[0].c_str(), held("identity/secret")));
    everythingIsStored();
}

// Somebody typed the code and opened a mode before the page had heard of it.
void test_an_owner_who_comes_while_a_mode_opens_is_stored_at_rest() {
    switchOn();
    fake::dashboard = [](const std::string &path) -> std::string {
        if (path == "/api/ossm/v2/pairing") {
            return R"({"status":"unpaired","isPaired":false,"code":"ABC234","pairingId":"1","expiresIn":300})";
        }
        fake::page = "simplePenetration.idle";
        rod.runs = true;
        Preferences::writes = 0;
        return std::string(R"({"status":"paired",)") + owned.substr(1);
    };
    fake::page = "pairing.idle";
    pages::checkPairing();
    TEST_ASSERT_EQUAL(2, fake::requests.size());
    TEST_ASSERT_TRUE(pages::isOssmPaired());
    TEST_ASSERT_EQUAL_STRING("1", held("pairing/codeOut"));
    pass(5000);
    TEST_ASSERT_EQUAL(0, Preferences::writes);
    fake::page = "menu.idle";
    rod.runs = false;
    pass(25);
    TEST_ASSERT_EQUAL_STRING("1", held("pairing/paired"));
    TEST_ASSERT_EQUAL_STRING("0", held("pairing/codeOut"));
    TEST_ASSERT_EQUAL_STRING((std::string(ownLogin) + ":" + ownPassword).c_str(), held("identity/broker"));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_first_sign_in_is_stored_before_mqtt_starts);
    RUN_TEST(test_an_answer_in_a_mode_waits_for_rest);
    RUN_TEST(test_a_new_ossm_makes_its_secret_at_rest);
    RUN_TEST(test_an_owner_who_comes_while_a_mode_opens_is_stored_at_rest);
    return UNITY_END();
}
