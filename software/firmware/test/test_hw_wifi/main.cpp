/**
 * Hardware WiFi Tests — require USB-connected OSSM
 *
 * Run:  pio test -e development -f test_hw_wifi
 *
 * These tests verify that the Wi-Fi driver is the one place that stores a
 * network, the WiFi config BLE characteristic, and the WiFi status JSON output
 * on real hardware. No motor motion is commanded.
 *
 * The characteristic's read is {"connected": true|false} and nothing else.
 * A write answers "ok:wifi:connecting" and connects on a task of its own;
 * outside the setup window (lib/OSSMLogic/src/wifi_window.h, native suite
 * test_wifi_window) it answers "fail:wifi:locked" or "fail:wifi:busy_motion".
 *
 * NOTE: The machine's own network is put back at the end.
 */

#include <Arduino.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <unity.h>

#include "constants/Config.h"
#include "constants/Pins.h"
#include "services/communication/nimble.h"
#include "services/communication/wifi.hpp"
#include "services/wm.h"

// ─── Globals ───────────────────────────────────────────────

static NimBLEServer* testServer = nullptr;
static NimBLEService* testService = nullptr;
static NimBLECharacteristic* wifiChar = nullptr;

// The driver's network from before the tests.
static wifi_config_t savedNetwork = {};

// ─── Helpers ───────────────────────────────────────────────

static void writeOldCopy() {
    Preferences prefs;
    prefs.begin("wifi", false);
    prefs.putString("ssid", "TestSSID_HW");
    prefs.putString("password", "TestPass123");
    prefs.end();
}

// A network beside the driver's own memory.
static bool hasOldCopy() {
    Preferences prefs;
    if (!prefs.begin("wifi", true)) return false;
    const bool there = prefs.isKey("ssid") || prefs.isKey("password");
    prefs.end();
    return there;
}

void setUp(void) {}
void tearDown(void) {}

// ─── WiFi Init Tests ───────────────────────────────────────

/**
 * WiFi module initialises without crash (station mode).
 */
void test_wifi_initialises(void) {
    TEST_ASSERT_TRUE_MESSAGE(
        WiFi.mode(WIFI_STA),
        "Failed to set WiFi to station mode");
}

// ─── Where a network is stored ─────────────────────────────

/**
 * A copy beside the driver's memory is gone after the start (setup() wrote one
 * before initWM()).
 */
void test_the_old_copy_is_removed_at_the_start(void) {
    TEST_ASSERT_FALSE(hasOldCopy());
}

/**
 * Reset Wi-Fi: the driver has no network any more, and there is no copy.
 */
void test_reset_leaves_no_network(void) {
    forgetWiFi();
    TEST_ASSERT_TRUE(WiFi.mode(WIFI_STA));
    wifi_config_t stored = {};
    TEST_ASSERT_EQUAL(ESP_OK, esp_wifi_get_config(WIFI_IF_STA, &stored));
    TEST_ASSERT_EQUAL(0, stored.sta.ssid[0]);
    TEST_ASSERT_EQUAL(0, stored.sta.password[0]);
    TEST_ASSERT_FALSE(hasOldCopy());
}

// ─── WiFi Status JSON Tests ────────────────────────────────

/**
 * getWiFiStatus should return valid JSON with only the "connected" key.
 */
void test_wifi_status_json_structure(void) {
    String status = getWiFiStatus(bleWifiConnected());

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, status);
    TEST_ASSERT_TRUE_MESSAGE(
        err == DeserializationError::Ok,
        "getWiFiStatus should return valid JSON");

    TEST_ASSERT_TRUE_MESSAGE(
        doc["connected"].is<bool>(),
        "Status JSON must contain a boolean 'connected' key");
    TEST_ASSERT_EQUAL_MESSAGE(
        1, doc.as<JsonObject>().size(),
        "Status JSON must contain only 'connected'");
}

/**
 * When disconnected, status should report connected=false, and not the
 * saved network's name.
 */
void test_wifi_status_when_disconnected(void) {
    // Ensure we're disconnected for this test
    if (WiFi.status() == WL_CONNECTED) {
        WiFi.disconnect(true);
        delay(500);
    }

    String status = getWiFiStatus(bleWifiConnected());
    JsonDocument doc;
    deserializeJson(doc, status);

    TEST_ASSERT_FALSE_MESSAGE(
        doc["connected"].as<bool>(),
        "Should report disconnected when WiFi is off");
    TEST_ASSERT_FALSE_MESSAGE(
        doc["ssid"].is<JsonVariant>(),
        "Status must not report the saved SSID");
    TEST_ASSERT_FALSE_MESSAGE(
        doc["ip"].is<JsonVariant>(),
        "Status must not report an IP address");
    TEST_ASSERT_FALSE_MESSAGE(
        doc["rssi"].is<JsonVariant>(),
        "Status must not report RSSI");
}

// ─── BLE WiFi Config Characteristic Tests ──────────────────

/**
 * The WiFi config BLE characteristic should be created successfully.
 */
void test_wifi_characteristic_created(void) {
    TEST_ASSERT_NOT_NULL_MESSAGE(
        wifiChar, "WiFi config characteristic creation failed");
}

/**
 * The WiFi config characteristic should support READ and WRITE.
 */
void test_wifi_characteristic_properties(void) {
    uint16_t props = wifiChar->getProperties();

    TEST_ASSERT_TRUE_MESSAGE(
        props & NIMBLE_PROPERTY::READ,
        "WiFi config characteristic must support READ");
    TEST_ASSERT_TRUE_MESSAGE(
        props & NIMBLE_PROPERTY::WRITE,
        "WiFi config characteristic must support WRITE");
}

/**
 * The WiFi config characteristic UUID should match.
 */
void test_wifi_characteristic_uuid(void) {
    NimBLEUUID expectedUUID(CHARACTERISTIC_WIFI_CONFIG_UUID);
    NimBLEUUID actualUUID = wifiChar->getUUID();

    TEST_ASSERT_TRUE_MESSAGE(
        actualUUID == expectedUUID,
        "WiFi config characteristic UUID mismatch");
}

/**
 * The WiFi config characteristic initial value should be valid JSON
 * (set to WiFi status on init): {"connected": true|false}.
 */
void test_wifi_characteristic_initial_value_is_json(void) {
    std::string raw = wifiChar->getValue();
    String value = String(raw.c_str());

    JsonDocument doc;
    DeserializationError err = deserializeJson(doc, value);
    TEST_ASSERT_TRUE_MESSAGE(
        err == DeserializationError::Ok,
        "WiFi config characteristic initial value should be valid JSON");
    TEST_ASSERT_TRUE_MESSAGE(
        doc["connected"].is<bool>(),
        "Initial value must contain a boolean 'connected' key");
    TEST_ASSERT_EQUAL_MESSAGE(
        1, doc.as<JsonObject>().size(),
        "Initial value must contain only 'connected'");
}

// ─── A network that cannot be joined ───────────────────────

/**
 * Joining a network that is not there fails, and leaves the machine the
 * network it had.
 */
void test_a_failed_join_keeps_the_old_network(void) {
    wifi_config_t before = {}, after = {};
    esp_wifi_get_config(WIFI_IF_STA, &before);
    TEST_ASSERT_FALSE(
        setup_join::join("NONEXISTENT_NETWORK_12345", "badpass99"));
    TEST_ASSERT_FALSE(setup_join::running());
    esp_wifi_get_config(WIFI_IF_STA, &after);
    TEST_ASSERT_EQUAL_MEMORY(before.sta.ssid, after.sta.ssid,
                             sizeof(before.sta.ssid));
    TEST_ASSERT_EQUAL_MEMORY(before.sta.password, after.sta.password,
                             sizeof(before.sta.password));
    TEST_ASSERT_FALSE(hasOldCopy());
}

// ─── Runner ─────────────────────────────────────────────────

void setup() {
    delay(2000);  // give serial monitor time to connect

    // Disable motor driver before enabling radios — without initBoard(),
    // motor GPIOs float and the active-low enable pin can enable the driver.
    pinMode(Pins::Driver::motorEnablePin, OUTPUT);
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);

    // Initialise WiFi, with a copy beside the driver's memory
    WiFi.mode(WIFI_STA);
    esp_wifi_get_config(WIFI_IF_STA, &savedNetwork);
    writeOldCopy();
    initWM();
    delay(500);

    // Initialise NimBLE for characteristic tests
    NimBLEDevice::init("OSSM");
    NimBLEDevice::setSecurityAuth(BLE_SM_PAIR_AUTHREQ_SC);
    testServer = NimBLEDevice::createServer();
    testService = testServer->createService(SERVICE_UUID);

    wifiChar = initWiFiConfigCharacteristic(
        testService, NimBLEUUID(CHARACTERISTIC_WIFI_CONFIG_UUID));

    testService->start();

    UNITY_BEGIN();

    // WiFi init
    RUN_TEST(test_wifi_initialises);

    // Where a network is stored
    RUN_TEST(test_the_old_copy_is_removed_at_the_start);

    // WiFi status JSON
    RUN_TEST(test_wifi_status_json_structure);
    RUN_TEST(test_wifi_status_when_disconnected);

    // BLE WiFi config characteristic
    RUN_TEST(test_wifi_characteristic_created);
    RUN_TEST(test_wifi_characteristic_properties);
    RUN_TEST(test_wifi_characteristic_uuid);
    RUN_TEST(test_wifi_characteristic_initial_value_is_json);

    // Three tries, about ten seconds
    RUN_TEST(test_a_failed_join_keeps_the_old_network);

    // Last: it takes the network away
    RUN_TEST(test_reset_leaves_no_network);

    UNITY_END();

    WiFi.mode(WIFI_STA);
    esp_wifi_set_config(WIFI_IF_STA, &savedNetwork);
}

void loop() {}
