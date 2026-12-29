#pragma once

// An OSSM that is online, or not.

#include <Arduino.h>

constexpr int WL_CONNECTED = 3;
struct WiFiClass {
    struct Address {
        String toString() const { return "0.0.0.0"; }
    };
    static inline bool online = false;
    static int status() { return online ? WL_CONNECTED : 0; }
    int RSSI() const { return -50; }
    Address localIP() const { return {}; }
};
inline WiFiClass WiFi;
