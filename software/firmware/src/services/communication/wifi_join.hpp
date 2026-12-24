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

// The network for the connect task. It is in RAM only: the Wi-Fi driver is the
// one place that stores a network, and Reset Wi-Fi clears it there.
struct BleWifiJoin {
    String ssid;
    String password;
    // The characteristic whose value takes the outcome, or nullptr to leave
    // every characteristic alone.
    NimBLECharacteristic *answerTo;
};

// connectWiFi() waits up to 10 s for the station, so it runs here and not on
// the host task.
inline void bleWifiJoinTask(void *pvParameters) {
    {
        const std::unique_ptr<BleWifiJoin> join(
            static_cast<BleWifiJoin *>(pvParameters));
        const bool connected = connectWiFi(join->ssid, join->password);
        if (connected) {
            ESP_LOGI("BLE_WIFI", "WiFi connected");
        } else {
            ESP_LOGW("BLE_WIFI", "WiFi connection failed");
        }
        if (join->answerTo != nullptr) {
            join->answerTo->setValue(connected ? "ok:wifi:connected"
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
    std::unique_ptr<BleWifiJoin> join(new (std::nothrow) BleWifiJoin{
        ssid, password, taskAnswers ? answer : nullptr});
    // A String that finds no memory for its copy stays empty.
    if (join == nullptr || join->ssid != ssid || join->password != password) {
        bleWifiJoinRunning = false;
        answer->setValue("fail:wifi:save_failed");
        return;
    }
    answer->setValue("ok:wifi:connecting");
    // One look only: the host task must not wait for internal RAM.
    if (xTaskCreate(bleWifiJoinTask, "wifiConnect",
                    4 * configMINIMAL_STACK_SIZE, join.get(), 1, nullptr) ==
        pdPASS) {
        // The task has it now, and frees it.
        join.release();
    } else {
        ESP_LOGE("BLE_WIFI",
                 "Could not create wifiConnect: internal free=%u largest=%u",
                 static_cast<unsigned>(heap_caps_get_free_size(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                 static_cast<unsigned>(heap_caps_get_largest_free_block(
                     MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
        bleWifiJoinRunning = false;
        answer->setValue("fail:wifi:connection_failed");
    }
}

#endif  // OSSM_COMMUNICATION_WIFI_JOIN_HPP
