#pragma once

// What RadBle.h names of the radio's library. Nothing here is connected.

#include <cstdint>
#include <string>

#define MYNEWT_VAL(name) MYNEWT_VAL_##name
#define MYNEWT_VAL_BLE_MAX_CONNECTIONS 4
constexpr uint16_t BLE_HS_CONN_HANDLE_NONE = 0xffff;

class NimBLEAddress;
class NimBLECharacteristic;
class NimBLEConnInfo;
class NimBLEService;
struct NimBLEServer {
    int getConnectedCount() const { return 1; }
};
namespace NIMBLE_PROPERTY {
enum : uint32_t { READ = 0x0002, WRITE_NR = 0x0004, WRITE = 0x0008, NOTIFY = 0x0010, INDICATE = 0x0020,
                  READ_ENC = 0x0200, READ_AUTHEN = 0x0400, WRITE_ENC = 0x1000, WRITE_AUTHEN = 0x2000 };
}
