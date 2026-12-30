#pragma once

// The part of RAD BLE and of its Bluetooth library that a new name uses.

#include <Arduino.h>

struct NimBLEServer;
struct NimBLEConnInfo {};
struct NimBLEUUID {};
struct NimBLECharacteristicCallbacks;

struct NimBLECharacteristic {
    String value;
    NimBLECharacteristicCallbacks *callbacks = nullptr;
    String getValue() const { return value; }
    void setValue(const std::string &next) { value = next.c_str(); }
    void setCallbacks(NimBLECharacteristicCallbacks *next) { callbacks = next; }
};
struct NimBLECharacteristicCallbacks {
    virtual ~NimBLECharacteristicCallbacks() = default;
    virtual void onWrite(NimBLECharacteristic *, NimBLEConnInfo &) {}
    virtual void onRead(NimBLECharacteristic *, NimBLEConnInfo &) {}
};
struct NimBLEService {
    NimBLECharacteristic characteristic;
    NimBLECharacteristic *createCharacteristic(NimBLEUUID, uint32_t) { return &characteristic; }
};
namespace NIMBLE_PROPERTY {
constexpr uint32_t READ = 1, WRITE = 2;
}

namespace radble {
constexpr size_t DEVICE_NAME_MAX_BYTES = 24;
struct Server {};
String loadDeviceName(const char *legacy);
bool persistDeviceName(const String &name);
}  // namespace radble
