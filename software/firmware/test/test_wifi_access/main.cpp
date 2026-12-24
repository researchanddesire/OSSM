// Which RAD BLE requests change the OSSM's Wi-Fi network
// (src/services/communication/wifi_access.h).
#include <unity.h>

#include <cstring>
#include <initializer_list>

#include "services/communication/wifi_access.h"

using wifi_access::changesNetwork;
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
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_joining_forgetting_and_opening_setup_change_the_network);
    RUN_TEST(test_everything_else_stays_open);
    RUN_TEST(test_a_refusal_says_what_to_do);
    return UNITY_END();
}
