#pragma once

#include <Arduino.h>

constexpr int WL_CONNECTED = 3;
struct {
    int status() const { return WL_CONNECTED; }
    String macAddress() const { return "24:6F:28:00:00:01"; }
} WiFi;
struct {
    uint64_t getEfuseMac() const { return 0x24; }
} ESP;
