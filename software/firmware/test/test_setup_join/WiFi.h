#pragma once

// The station and the driver's memory, as far as services/setup_join.cpp uses
// them. test_setup_join/main.cpp plays the router.

#include <stdint.h>
#include <string.h>

#include <functional>

typedef int esp_err_t;
constexpr esp_err_t ESP_OK = 0;
// What the driver answers while only the access point is on.
constexpr esp_err_t ESP_ERR_WIFI_IF = 0x3004;

struct wifi_sta_config_t {
    uint8_t ssid[32];
    uint8_t password[64];
    struct {
        int8_t rssi;
    } threshold;
};
union wifi_config_t {
    wifi_sta_config_t sta;
};
enum wifi_storage_t { WIFI_STORAGE_FLASH, WIFI_STORAGE_RAM };
enum wifi_interface_t { WIFI_IF_STA };
enum {
    WIFI_REASON_UNSPECIFIED = 1,
    WIFI_REASON_ASSOC_LEAVE = 8,
    WIFI_REASON_MIC_FAILURE = 14,
    WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT = 15,
    WIFI_REASON_NO_AP_FOUND = 201,
    WIFI_REASON_AUTH_FAIL = 202,
    WIFI_REASON_HANDSHAKE_TIMEOUT = 204,
};
enum wl_status_t { WL_DISCONNECTED, WL_CONNECTED };
enum WiFiEvent_t { ARDUINO_EVENT_WIFI_STA_DISCONNECTED };
struct WiFiEventInfo_t {
    struct {
        uint8_t reason;
    } wifi_sta_disconnected;
};

struct Station {
    bool on, connected, autoReconnect;
    wifi_storage_t storage;
    wifi_config_t ram, flash;
    int flashWrites;
    std::function<void(WiFiEvent_t, WiFiEventInfo_t)> lost;

    void onEvent(std::function<void(WiFiEvent_t, WiFiEventInfo_t)> handler, WiFiEvent_t) { lost = handler; }
    void setAutoReconnect(bool wanted) { autoReconnect = wanted; }
    bool enableSTA(bool wanted) {
        on = wanted;
        if (!on) connected = false;
        return true;
    }
    wl_status_t status() const { return connected ? WL_CONNECTED : WL_DISCONNECTED; }
    void disconnect() { connected = false; }
    void begin(const char *name, const char *password, int, const uint8_t *, bool);
};
extern Station WiFi;

esp_err_t esp_wifi_get_config(wifi_interface_t, wifi_config_t *);
esp_err_t esp_wifi_set_config(wifi_interface_t, wifi_config_t *);
esp_err_t esp_wifi_set_storage(wifi_storage_t);
esp_err_t esp_wifi_connect();
