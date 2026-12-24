#pragma once

// Which RAD BLE requests change the OSSM's Wi-Fi network, and what one of them
// is told while it is refused. The rule itself is the one of the older
// Bluetooth writes (lib/OSSMLogic/src/wifi_window.h): an OSSM that has been
// without Wi-Fi for a minute, or is not yet paired to a dashboard account, is
// being set up and takes them. Afterwards they need a Wi-Fi or pairing page opened on the OSSM.
// Looking for networks and reading the connection stay open.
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

struct Refusal {
    const char *code;
    const char *message;
};

inline Refusal refusal(wifi_window::Verdict verdict) {
    if (verdict == wifi_window::Verdict::BusyMotion)
        return {"invalid_state", "Stop the OSSM before changing its Wi-Fi"};
    if (verdict == wifi_window::Verdict::BusyJoining)
        return {"invalid_state", "The OSSM is joining a Wi-Fi network"};
    return {"unauthorized", "Open Wi-Fi Setup on the OSSM first"};
}

}  // namespace wifi_access
