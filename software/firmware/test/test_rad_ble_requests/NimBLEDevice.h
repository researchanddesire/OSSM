#pragma once

// What RadBle.h names of the radio's library. Nothing here is connected.

#include <cstdint>
#include <string>

#define MYNEWT_VAL(name) MYNEWT_VAL_##name
#define MYNEWT_VAL_BLE_MAX_CONNECTIONS 4
constexpr uint16_t BLE_HS_CONN_HANDLE_NONE = 0xffff;

class NimBLECharacteristic;
struct NimBLEAddress {
    std::string toString() const { return ""; }
};
struct NimBLEConnInfo {
    uint16_t handle;
    uint16_t getConnHandle() const { return handle; }
    NimBLEAddress getAddress() const { return {}; }
};
struct NimBLEUUID {
    NimBLEUUID(const char *) {}
};
struct NimBLECharacteristicCallbacks {
    virtual void onRead(NimBLECharacteristic *, NimBLEConnInfo &) {}
    virtual void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t) {}
};
class NimBLECharacteristic {
public:
    std::string getValue() const { return ""; }
    template <class... Values> void setValue(const Values &...) {}
    void setCallbacks(NimBLECharacteristicCallbacks *) {}
};
struct NimBLEService {
    NimBLECharacteristic *createCharacteristic(const char *, uint32_t) { return nullptr; }
};
struct NimBLEServer;
struct NimBLEServerCallbacks {
    virtual void onConnect(NimBLEServer *, NimBLEConnInfo &) {}
    virtual void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) {}
    virtual void onMTUChange(uint16_t, NimBLEConnInfo &) {}
    virtual uint32_t onPassKeyDisplay() { return 0; }
    virtual void onConfirmPassKey(NimBLEConnInfo &, uint32_t) {}
    virtual void onAuthenticationComplete(NimBLEConnInfo &) {}
};
struct NimBLEServer {
    int connected = 1;
    int getConnectedCount() const { return connected; }
    void setCallbacks(NimBLEServerCallbacks *) {}
    NimBLEService *createService(const char *) { return nullptr; }
};
struct NimBLEAdvertising {
    bool isAdvertising() const { return true; }
    void start() {}
    void stop() {}
    void clearData() {}
    void enableScanResponse(bool) {}
    void setName(const std::string &) {}
    void addServiceUUID(const char *) {}
};
struct NimBLEDevice {
    static NimBLEAdvertising *getAdvertising() {
        static NimBLEAdvertising advertising;
        return &advertising;
    }
    static bool startAdvertising() { return true; }
    static NimBLEServer *createServer() { return nullptr; }
    static void init(const std::string &) {}
    static void setDeviceName(const std::string &) {}
    static void setMTU(uint16_t) {}
    static void setSecurityAuth(bool, bool, bool) {}
};
inline bool linkIsGone = false;
inline int ble_gap_conn_find(uint16_t, void *) { return linkIsGone ? 7 : 0; }
namespace NIMBLE_PROPERTY {
enum : uint32_t { READ = 0x0002, WRITE_NR = 0x0004, WRITE = 0x0008, NOTIFY = 0x0010, INDICATE = 0x0020,
                  READ_ENC = 0x0200, READ_AUTHEN = 0x0400, WRITE_ENC = 0x1000, WRITE_AUTHEN = 0x2000 };
}
