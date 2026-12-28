#ifndef OSSM_STATE_GUARDS_H
#define OSSM_STATE_GUARDS_H

#include <WiFi.h>

#include "../../constants/Menu.h"
#include "ble.h"

// Forward declarations for guard implementations (defined in guards.cpp)
bool ossmIsStrokeTooShort();
bool ossmIsNotHomed();
bool ossmIsPreflightSafe();
Menu ossmGetMenuOption();
bool ossmSetupNetworkLocked();
struct MotorSafetyFault;
bool ossmMotorSafetyEventCurrent(const MotorSafetyFault &event);
struct PairingEnded;
bool ossmPairingWindowEnded(const PairingEnded &event, bool paired);

namespace guards {

    constexpr auto currentSafetyFault = [](const MotorSafetyFault &event) {
        return ossmMotorSafetyEventCurrent(event);
    };

    // Guard for checking if stroke is too short
    constexpr auto isStrokeTooShort = []() {
#ifdef AJ_DEVELOPMENT_HARDWARE
        return false;
#else
        return ossmIsStrokeTooShort();
#endif
    };

    // Guard for checking menu option - returns a lambda that checks if current option matches
    constexpr auto isOption = [](Menu option) {
        return [option]() { return ossmGetMenuOption() == option; };
    };

    // Guard for checking if preflight is safe
    constexpr auto isPreflightSafe = []() {
#ifdef AJ_DEVELOPMENT_HARDWARE
        return true;
#else
        return ossmIsPreflightSafe();
#endif
    };

    // Guard for checking if this is the first homing
    constexpr auto isFirstHomed = []() {
        static bool firstHomed = true;
        if (firstHomed) {
            firstHomed = false;
            return true;
        }
        return false;
    };

    // Guard for checking if not homed
    constexpr auto isNotHomed = []() { return ossmIsNotHomed(); };

    // Guard for checking if online
    constexpr auto isOnline = []() { return WiFiClass::status() == WL_CONNECTED; };

    // The pairing window on the screen has ended, with an owner or without.
    constexpr auto windowPaired = [](const PairingEnded &event) {
        return ossmPairingWindowEnded(event, true);
    };
    constexpr auto windowFailed = [](const PairingEnded &event) {
        return ossmPairingWindowEnded(event, false);
    };

    // The setup network has no password, so a press that doesn't come from the
    // OSSM's own button doesn't always open it (wifi_window::mayOpenSetup).
    constexpr auto setupLocked = []() { return ossmSetupNetworkLocked(); };

    // A menu action requested over BLE (RADR/app) fails without Wi-Fi instead of
    // opening the setup network, and so does any press that may not open it.
    constexpr auto needsWifi = []() { return bleState.remoteMenuAction || ossmSetupNetworkLocked(); };

}  // namespace guards

#endif  // OSSM_STATE_GUARDS_H
