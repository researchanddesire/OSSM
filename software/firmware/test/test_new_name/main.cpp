// A new name over Bluetooth restarts the OSSM, so it waits until the OSSM is
// out of use. The real characteristic of rename.hpp gets the names here.

#include <Arduino.h>
#undef abs
#undef round
#undef min
#undef max
#include <unity.h>

#include <string>

#include "RadBle.h"

namespace {
std::string page, storedName;
bool updateOverBluetooth;
int restarts;
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
struct {
    template <class... Values> void printf(const char *, const Values &...) {}
} silentSerial;
struct {
    void restart() { ++restarts; }
} chip;
}  // namespace
#define millis simulatedMillis
#define Serial silentSerial
#define ESP chip
#define ESP_LOGI(...) ((void)0)
#define ESP_LOGD(...) ((void)0)
using u32_t = uint32_t;

// services/communication/ble_pairing.h
#define OSSM_COMMUNICATION_BLE_PAIRING_H
namespace ble_pairing {
constexpr uint32_t protect(uint32_t properties) { return properties; }
}

// ossm/OSSM.h
#define OSSM_SOFTWARE_OSSM_H

#include "services/communication/rad_ble.h"
String stateForLegacyCommands() { return updateOverBluetooth ? "update.installing" : page.c_str(); }
String radble::loadDeviceName(const char *) { return storedName.c_str(); }
bool radble::persistDeviceName(const String &name) {
    storedName = name.c_str();
    return true;
}

// The String of the tests has no isEmpty().
struct DeviceString : String {
    using String::String;
    DeviceString(const String &from) : String(from) {}
    bool isEmpty() const { return length() == 0; }
};
#define String DeviceString
#include "services/communication/rename.hpp"
#undef String

namespace {
NimBLEService service;
NimBLECharacteristic *name;

// An app writes a name while the OSSM shows this page.
void rename(const char *from) {
    page = from;
    storedName = "before";
    restarts = 0;
    nowMs += 5000;
    NimBLEConnInfo app;
    name->setValue("after");
    name->callbacks->onWrite(name, app);
    name->callbacks->onRead(name, app);
}
}  // namespace

void setUp() {
    updateOverBluetooth = false;
    name = initRenameConfigCharacteristic(&service, {});
}
void tearDown() {}

void test_a_new_name_at_rest() {
    for (const char *state : {"menu.idle", "help.idle", "wifi.idle", "pairing.idle", "update.idle", "error.idle",
                              "menu.beltSlipped", "menu.restarted"}) {
        rename(state);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("after", storedName.c_str(), state);
        TEST_ASSERT_EQUAL_INT_MESSAGE(1, restarts, state);
    }
}

// The name stays, the OSSM goes on, and a read answers with the name it kept.
void test_no_new_name_in_use() {
    for (const char *state :
         {"idle", "homing.forward", "homing.backward", "simplePenetration.idle", "strokeEngine.idle",
          "strokeEngine.preflight", "streaming.idle", "pressureHold.idle", "teach.idle", "findDepth.idle",
          "rampTest.idle", "beltTension.idle", "stiffness.idle", "driveLab.idle", "update.installing"}) {
        rename(state);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("before", storedName.c_str(), state);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, restarts, state);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("before", name->getValue().c_str(), state);
    }
}

// The menu shows while an app sends an update.
void test_no_new_name_during_an_update_over_bluetooth() {
    updateOverBluetooth = true;
    rename("menu.idle");
    TEST_ASSERT_EQUAL_STRING("before", storedName.c_str());
    TEST_ASSERT_EQUAL_INT(0, restarts);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_new_name_at_rest);
    RUN_TEST(test_no_new_name_in_use);
    RUN_TEST(test_no_new_name_during_an_update_over_bluetooth);
    return UNITY_END();
}
