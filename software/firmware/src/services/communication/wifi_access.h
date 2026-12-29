#pragma once

// Which RAD BLE requests change the OSSM's Wi-Fi network or its name, and what
// one of them is told while it is refused. The rule for the network is the one
// of the older Bluetooth writes (lib/OSSMLogic/src/wifi_window.h): an OSSM that
// has been without Wi-Fi for a minute, or is not yet paired to a dashboard
// account, is being set up and takes them. Afterwards they need a Wi-Fi or
// pairing page opened on the OSSM. Reading the connection stays open, and so
// does looking for networks unless the OSSM is joining one.
//
// Free of Arduino, so the native tests cover it (test/test_wifi_access).

#include <cstring>

#include "wifi_window.h"

namespace wifi_access {

// Joining a network, forgetting it, or opening the setup page.
inline bool changesNetwork(const char *operation, const char *path) {
    if (operation == nullptr) return false;
    for (const char *change : {"wifi.configure", "wifi.connect", "wifi.forget"}) {
        if (std::strcmp(operation, change) == 0) return true;
    }
    return path != nullptr && std::strcmp(operation, "target.set") == 0 &&
           std::strcmp(path, "target.wifi") == 0;
}

// Looking for networks takes the OSSM off its own for some seconds. That time
// must not count as being without Wi-Fi.
inline bool interruptsWifi(const char *operation) {
    return operation != nullptr && std::strcmp(operation, "wifi.scan") == 0;
}

// A new network and a new name go to flash at once, and a flash write holds up
// both cores.
inline bool writesFlash(const char *operation, const char *path) {
    if (operation == nullptr) return false;
    if (std::strncmp(operation, "wifi.", 5) == 0) return changesNetwork(operation, path);
    return path != nullptr && std::strcmp(path, "device.name") == 0 &&
           std::strcmp(operation, "setting.read") != 0;
}

struct Refusal {
    const char *code = nullptr;
    const char *message = nullptr;
};

inline Refusal refusal(wifi_window::Verdict verdict) {
    if (verdict == wifi_window::Verdict::BusyMotion)
        return {"invalid_state", "Stop the OSSM before changing its Wi-Fi"};
    if (verdict == wifi_window::Verdict::BusyJoining)
        return {"invalid_state", "The OSSM is joining a Wi-Fi network"};
    return {"unauthorized", "Open Wi-Fi Setup on the OSSM first"};
}

// Whether the rules here have a say in this request.
inline bool concerns(const char *operation, const char *path) {
    return changesNetwork(operation, path) || interruptsWifi(operation) || writesFlash(operation, path);
}

// Why this request is refused now, without a code when it is not. `inUse` as in
// remote_request::isInUse(): it homes, or is in a mode or in the belt test.
inline Refusal refuses(const char *operation, const char *path, wifi_window::Verdict verdict, bool inUse) {
    if (changesNetwork(operation, path) && verdict != wifi_window::Verdict::Allow) return wifi_access::refusal(verdict);
    if (interruptsWifi(operation) && verdict == wifi_window::Verdict::BusyJoining) return wifi_access::refusal(verdict);
    if (writesFlash(operation, path) && inUse) return {"invalid_state", "Wait until the OSSM is back in its menu"};
    return {};
}

}  // namespace wifi_access
