// Which RAD BLE requests change the OSSM's Wi-Fi network
// (src/services/communication/wifi_access.h).
#include <unity.h>

#include <fstream>
#include <iterator>
#include <string>

#include <cstring>
#include <initializer_list>

#include "services/communication/wifi_access.h"

using wifi_access::changesNetwork;
using wifi_access::interruptsWifi;
using wifi_window::Verdict;

void setUp() {}
void tearDown() {}

void test_joining_forgetting_and_opening_setup_change_the_network() {
    for (const char *operation :
         {"wifi.configure", "wifi.connect", "wifi.forget"}) {
        TEST_ASSERT_TRUE_MESSAGE(changesNetwork(operation, ""), operation);
        TEST_ASSERT_TRUE_MESSAGE(changesNetwork(operation, nullptr), operation);
    }
    TEST_ASSERT_TRUE(changesNetwork("target.set", "target.wifi"));
}

void test_everything_else_stays_open() {
    for (const char *operation :
         {"wifi.scan", "wifi.status", "system.restart", "ota.start", "", "wifi"}) {
        TEST_ASSERT_FALSE_MESSAGE(changesNetwork(operation, ""), operation);
    }
    for (const char *path : {"target.menu", "target.pairing", "target.update",
                             "target.strokeEngine", "target.wifi2", ""}) {
        TEST_ASSERT_FALSE_MESSAGE(changesNetwork("target.set", path), path);
    }
    TEST_ASSERT_FALSE(changesNetwork("target.set", nullptr));
    TEST_ASSERT_FALSE(changesNetwork("setting.write", "target.wifi"));
    TEST_ASSERT_FALSE(changesNetwork(nullptr, nullptr));
}

void test_a_refusal_says_what_to_do() {
    const auto locked = wifi_access::refusal(Verdict::LockedOnline);
    TEST_ASSERT_EQUAL_STRING("unauthorized", locked.code);
    TEST_ASSERT_NOT_NULL(std::strstr(locked.message, "on the OSSM"));
    const auto busy = wifi_access::refusal(Verdict::BusyMotion);
    TEST_ASSERT_EQUAL_STRING("invalid_state", busy.code);
    TEST_ASSERT_NOT_NULL(std::strstr(busy.message, "Stop"));
    const auto joining = wifi_access::refusal(Verdict::BusyJoining);
    TEST_ASSERT_EQUAL_STRING("invalid_state", joining.code);
    TEST_ASSERT_NOT_NULL(std::strstr(joining.message, "joining"));
}

void test_looking_for_networks_interrupts_the_wifi() {
    TEST_ASSERT_TRUE(interruptsWifi("wifi.scan"));
    for (const char *operation : {"wifi.status", "wifi.configure", "state.read", ""}) {
        TEST_ASSERT_FALSE_MESSAGE(interruptsWifi(operation), operation);
    }
    TEST_ASSERT_FALSE(interruptsWifi(nullptr));
}

// The first request may come as soon as Bluetooth is on, long before the
// homing run is over. The stored pairing has to be known by then.
void test_the_pairing_is_read_before_bluetooth_starts() {
    std::ifstream file("src/main.cpp");
    const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
    const auto read = text.find("pages::loadStoredPairing();");
    const auto bluetooth = text.find("initNimble();");
    TEST_ASSERT_TRUE(read != std::string::npos);
    TEST_ASSERT_TRUE(bluetooth != std::string::npos);
    TEST_ASSERT_TRUE(read < bluetooth);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_joining_forgetting_and_opening_setup_change_the_network);
    RUN_TEST(test_everything_else_stays_open);
    RUN_TEST(test_a_refusal_says_what_to_do);
    RUN_TEST(test_looking_for_networks_interrupts_the_wifi);
    RUN_TEST(test_the_pairing_is_read_before_bluetooth_starts);
    return UNITY_END();
}
