#ifndef OSSM_COMMUNICATION_WIFI_JOIN_HPP
#define OSSM_COMMUNICATION_WIFI_JOIN_HPP

#include <NimBLECharacteristic.h>
#include <WiFi.h>
#include <esp_heap_caps.h>

#include <atomic>
#include <memory>
#include <new>
#include <string>

#include "Arduino.h"
#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "ossm/pages/wifi.h"
#include "remote_request.h"
#include "services/setup_join.h"
#include "services/wm.h"
#include "wifi_window.h"

// What the two Bluetooth Wi-Fi writes share: the legacy Wi-Fi characteristic
// (`set:wifi:`, wifi.hpp) and the pairing characteristic (`9;`, pairing.hpp).
// Their callbacks run on the NimBLE host task.

// Whether a Bluetooth request may change the Wi-Fi network now
// (lib/OSSMLogic/src/wifi_window.h). Asked before anything is saved, by RAD
// BLE's Wi-Fi requests too (wifi_access.h).
inline wifi_window::Verdict bleWifiWriteVerdict() {
    if (setup_join::running()) return wifi_window::Verdict::BusyJoining;
    String state;
    OSSM::writeStateName(state);
    const std::string name(state.c_str());
    return wifi_window::decide(!wifiCountsAsOffline(),
                               pages::isOssmPaired(),
                               wifi_window::isSetupPage(name) &&
                                   pages::setupPageOpenedOnDevice(),
                               remote_request::isPlayMode(name));
}

// One connect attempt at a time, from either characteristic.
inline std::atomic<bool> bleWifiJoinRunning{false};

// What both characteristics answer for "connected" after a write.
inline wifi_window::JoinAnswer bleWifiAnswer;

inline bool bleWifiConnected() {
    return bleWifiAnswer.connected(WiFi.status() == WL_CONNECTED, millis());
}

// The network for the connect task. It is in RAM only: the Wi-Fi driver is the
// one place that stores a network, and Reset Wi-Fi clears it there.
struct BleWifiJoin {
    String ssid;
    String password;
    // The characteristic whose value takes the outcome, or nullptr to leave
    // every characteristic alone.
    NimBLECharacteristic *answerTo;
};

// setup_join::join() can take half a minute, so it runs here and not on the
// host task.
inline void bleWifiJoinTask(void *pvParameters) {
    {
        const std::unique_ptr<BleWifiJoin> network(
            static_cast<BleWifiJoin *>(pvParameters));
        const bool joined = setup_join::join(network->ssid.c_str(),
                                             network->password.c_str());
        bleWifiAnswer.ended(joined, millis());
        if (joined) {
            ESP_LOGI("BLE_WIFI", "WiFi connected");
        } else {
            ESP_LOGW("BLE_WIFI", "WiFi connection failed");
            // An open setup page does this when it closes.
            if ((WiFi.getMode() & WIFI_MODE_AP) == 0) lookForOwnNetwork();
        }
        if (network->answerTo != nullptr) {
            network->answerTo->setValue(joined ? "ok:wifi:connected"
                                               : "fail:wifi:connection_failed");
        }
    }
    bleWifiJoinRunning = false;
    vTaskDelete(nullptr);
}

// Starts the connect task with this network. Call only after
// bleWifiWriteVerdict() allowed the write. Answers on `answer`:
// "ok:wifi:connecting" (set before the task exists), "fail:wifi:busy" while
// another attempt runs, "fail:wifi:save_failed" without the memory for it, or
// "fail:wifi:connection_failed" when the task cannot be created. With
// `taskAnswers` the task sets the outcome on `answer` too.
inline void startBleWifiJoin(const String &ssid, const String &password,
                             NimBLECharacteristic *answer, bool taskAnswers) {
    if (bleWifiJoinRunning.exchange(true)) {
        ESP_LOGW("BLE_WIFI", "WiFi connect already in progress");
        answer->setValue("fail:wifi:busy");
        return;
    }
    bleWifiAnswer.began();
    const auto fail = [answer](const char *why) {
        bleWifiAnswer.ended(false, millis());
        bleWifiJoinRunning = false;
        answer->setValue(why);
    };
    std::unique_ptr<BleWifiJoin> network(new (std::nothrow) BleWifiJoin{
        ssid, password, taskAnswers ? answer : nullptr});
    // A String that finds no memory for its copy stays empty.
    if (network == nullptr || network->ssid != ssid ||
        network->password != password) {
        fail("fail:wifi:save_failed");
        return;
    }
    answer->setValue("ok:wifi:connecting");
    // One look only: the host task must not wait for internal RAM.
    if (xTaskCreate(bleWifiJoinTask, "wifiConnect",
                    4 * configMINIMAL_STACK_SIZE, network.get(), 1, nullptr) ==
        pdPASS) {
        // The task has it now, and frees it.
        network.release();
    } else {
        ESP_LOGE("BLE_WIFI",
                 "Could not create wifiConnect: internal free=%u largest=%u",
                 static_cast<unsigned>(heap_caps_get_free_size(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        fail("fail:wifi:connection_failed");
    }
}

#endif  // OSSM_COMMUNICATION_WIFI_JOIN_HPP
