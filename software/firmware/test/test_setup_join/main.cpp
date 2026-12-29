// A new network is joined before it is stored (services/setup_join.cpp). The
// real file runs here, with the driver of WiFi.h beside it.

#include <Arduino.h>
#undef abs
#undef round
#undef min
#undef max
#include <unity.h>

#include <functional>
#include <string>

#include "WiFi.h"

namespace {
std::string page;
uint32_t nowMs;
std::function<void()> meanwhile;
uint32_t simulatedMillis() { return nowMs; }
void wait(uint32_t ms) {
    nowMs += ms;
    if (meanwhile) meanwhile();
}
size_t copy(char *to, const char *from, size_t size) {
    strncpy(to, from, size - 1);
    to[size - 1] = '\0';
    return strlen(from);
}
struct Rod {
    bool runs;
    bool isRunning() const { return runs; }
} rod;
Rod *stepper = &rod;
}  // namespace
#define millis simulatedMillis
#define vTaskDelay wait
#define pdMS_TO_TICKS(ms) (ms)
#define strlcpy copy
#define ESP_LOGE(...) ((void)0)
#define ESP_LOGW(...) ((void)0)

// ossm/OSSM.h
#define OSSM_SOFTWARE_OSSM_H
struct OSSM {
    static void writeStateName(String &state) { state = page.c_str(); }
};
// services/stepper.h
#define SOFTWARE_STEPPER_H
// services/wm.h
#define OSSM_WM_H
enum { HTTP_GET, HTTP_POST };
struct {
    struct Server {
        int method() { return HTTP_POST; }
        String arg(const char *) { return ""; }
        void sendHeader(const char *, const char *) {}
        void send(int, const char *, const String &) {}
    } *server = nullptr;
} wm;

#include "services/setup_join.cpp"

namespace {
constexpr const char *home = "Home", *other = "Other", *right = "right-password";

const char *name(const wifi_config_t &config) { return reinterpret_cast<const char *>(config.sta.ssid); }

wifi_config_t network(const char *name, const char *password) {
    wifi_config_t config{};
    copy(reinterpret_cast<char *>(config.sta.ssid), name, sizeof config.sta.ssid);
    copy(reinterpret_cast<char *>(config.sta.password), password, sizeof config.sta.password);
    return config;
}

// What a restart would find.
void stored(const char *expected) { TEST_ASSERT_EQUAL_STRING(expected, name(WiFi.flash)); }

// What comes next goes to the flash again.
void atHome(const char *expected) {
    TEST_ASSERT_EQUAL_STRING(expected, name(WiFi.ram));
    TEST_ASSERT_EQUAL(WIFI_STORAGE_FLASH, WiFi.storage);
    TEST_ASSERT_TRUE(WiFi.autoReconnect);
    TEST_ASSERT_FALSE(setup_join::running());
    stored(expected);
}
}  // namespace

Station WiFi;

void Station::begin(const char *name, const char *password, int, const uint8_t *, bool) {
    wifi_config_t config = network(name, password);
    esp_wifi_set_config(WIFI_IF_STA, &config);
}

esp_err_t esp_wifi_get_config(wifi_interface_t, wifi_config_t *config) {
    *config = WiFi.ram;
    return ESP_OK;
}

esp_err_t esp_wifi_set_config(wifi_interface_t, wifi_config_t *config) {
    if (!WiFi.on) return ESP_ERR_WIFI_IF;
    // The driver leaves out the flash for the network it has in RAM.
    const bool same = memcmp(&WiFi.ram, config, sizeof *config) == 0;
    WiFi.ram = *config;
    if (WiFi.storage == WIFI_STORAGE_FLASH && !same) {
        WiFi.flash = *config;
        ++WiFi.flashWrites;
    }
    return ESP_OK;
}

esp_err_t esp_wifi_set_storage(wifi_storage_t storage) {
    WiFi.storage = storage;
    return ESP_OK;
}

esp_err_t esp_wifi_connect() {
    if (strcmp(reinterpret_cast<const char *>(WiFi.ram.sta.password), right) == 0) {
        WiFi.connected = true;
    } else {
        WiFiEventInfo_t info{};
        info.wifi_sta_disconnected.reason = WIFI_REASON_AUTH_FAIL;
        WiFi.lost(ARDUINO_EVENT_WIFI_STA_DISCONNECTED, info);
    }
    return ESP_OK;
}

void setUp() {
    page = "menu.idle";
    rod.runs = false;
    meanwhile = nullptr;
    WiFi.on = WiFi.connected = WiFi.autoReconnect = true;
    WiFi.storage = WIFI_STORAGE_FLASH;
    WiFi.ram = WiFi.flash = network(home, right);
    WiFi.flashWrites = 0;
    setup_join::begin();
}
void tearDown() {}

void test_a_network_that_is_joined_is_stored() {
    TEST_ASSERT_TRUE(setup_join::join(other, right));
    atHome(other);
    TEST_ASSERT_EQUAL(1, WiFi.flashWrites);
}

void test_a_wrong_password_leaves_the_own_network() {
    TEST_ASSERT_FALSE(setup_join::join(other, "wrong-password"));
    atHome(home);
    TEST_ASSERT_EQUAL(0, WiFi.flashWrites);
}

// WiFiManager switches the station off when it opens the setup network, at
// whatever moment of the join.
void test_wifi_setup_opened_during_a_join() {
    for (uint32_t opens = 0; opens <= 12000; opens += 50) {
        setUp();
        const uint32_t begin = nowMs;
        bool opened = false;
        meanwhile = [&] {
            if (opened || nowMs - begin < opens) return;
            opened = true;
            WiFi.disconnect();
            WiFi.enableSTA(false);
        };
        const bool joined = setup_join::join(other, opens % 100 == 0 ? right : "wrong-password");
        atHome(joined ? other : home);
        TEST_ASSERT_LESS_THAN_UINT32(35000, nowMs - begin);
    }
}

// A flash write holds up both cores.
void test_a_network_is_stored_only_at_rest() {
    for (const char *busy : {"simplePenetration.idle", "strokeEngine.idle", "streaming.idle", "homing.forward",
                             "update.installing"}) {
        setUp();
        page = busy;
        TEST_ASSERT_TRUE(setup_join::join(other, right));
        for (int pass = 0; pass < 100; ++pass) setup_join::storeAtRest();
        TEST_ASSERT_EQUAL_MESSAGE(0, WiFi.flashWrites, busy);
        stored(home);
        // The OSSM is on it all the same, and looks for it again by itself.
        TEST_ASSERT_FALSE(setup_join::running());
        TEST_ASSERT_TRUE(WiFi.connected && WiFi.autoReconnect);

        // The mode has ended, the rod still runs out.
        page = "menu.idle";
        rod.runs = true;
        setup_join::storeAtRest();
        TEST_ASSERT_EQUAL(0, WiFi.flashWrites);
        rod.runs = false;
        for (int pass = 0; pass < 100; ++pass) setup_join::storeAtRest();
        TEST_ASSERT_EQUAL(1, WiFi.flashWrites);
        atHome(other);
    }
}

// The next one is not refused because the last one still waits for its place.
void test_another_network_before_the_last_one_is_stored() {
    page = "streaming.idle";
    TEST_ASSERT_TRUE(setup_join::join(other, right));
    page = "menu.idle";
    TEST_ASSERT_TRUE(setup_join::join("Third", right));
    atHome("Third");
    page = "streaming.idle";
    TEST_ASSERT_TRUE(setup_join::join(other, right));
    page = "menu.idle";
    TEST_ASSERT_FALSE(setup_join::join("Fourth", "wrong-password"));
    atHome(other);
}

// The page was left in the middle of a login, with the station off.
void test_leaving_the_setup_page_brings_the_own_network_back() {
    page = "wifi.idle";
    WiFi.connected = false;
    TEST_ASSERT_TRUE(setup_join::save(other, "wrong-password"));
    for (int pass = 0; pass < 40; ++pass) {
        wait(50);
        setup_join::service();
    }
    TEST_ASSERT_TRUE(setup_join::running());
    WiFi.enableSTA(false);
    setup_join::cancel();
    atHome(home);
}

// Last: after Reset Wi-Fi the OSSM only restarts.
void test_reset_wifi_stores_nothing_afterwards() {
    page = "streaming.idle";
    TEST_ASSERT_TRUE(setup_join::join(other, right));
    page = "menu.idle";
    setup_join::drop();
    setup_join::storeAtRest();
    TEST_ASSERT_EQUAL(0, WiFi.flashWrites);
    TEST_ASSERT_EQUAL(WIFI_STORAGE_FLASH, WiFi.storage);
    TEST_ASSERT_TRUE(setup_join::running());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_network_that_is_joined_is_stored);
    RUN_TEST(test_a_wrong_password_leaves_the_own_network);
    RUN_TEST(test_wifi_setup_opened_during_a_join);
    RUN_TEST(test_a_network_is_stored_only_at_rest);
    RUN_TEST(test_another_network_before_the_last_one_is_stored);
    RUN_TEST(test_leaving_the_setup_page_brings_the_own_network_back);
    RUN_TEST(test_reset_wifi_stores_nothing_afterwards);
    return UNITY_END();
}
