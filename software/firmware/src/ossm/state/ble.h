#ifndef OSSM_STATE_BLE_H
#define OSSM_STATE_BLE_H

#include <atomic>
#include <cstdint>

#include "app_speed.h"

/**
 * BLE state - tracks Bluetooth Low Energy connection and command state
 */
struct BLEState {
    bool lastSpeedCommandWasFromBLE = false;
    bool hasActiveConnection = false;
    // True while a menu action (update, pairing, restart) was requested over
    // BLE rather than the physical button. Network pages use it to report a
    // failure back over BLE instead of dropping into the captive portal.
    bool remoteMenuAction = false;
    // True only while a Bluetooth command is entering a play mode and the
    // knob is not the speed limit: that mode starts at Bluetooth speed 0,
    // whatever the knob says (guard_logic::startsUnderBluetoothSpeed).
    bool startingUnderBluetoothSpeed = false;
};

extern BLEState bleState;

// Both the legacy command and leased setting use the established speed-source
// selection. The raw BLE setting alone leaves the current source unchanged.
void writeBleSpeed(float value, bool selectBleSource);

// The limit a connected app set. nimble.cpp feeds and reads it under its
// motion owner lock.
extern app_speed::Limit appSpeedLimit;

// The claim (services/display.h) of the page that found no memory, until the
// speed was asked for anew; 0: none. See PageSpeed (services/pageTask.h).
extern std::atomic<uint32_t> speedUnreadSince;

// The speed a mode starts with: 0, under the limit of a connected app when
// the knob is in charge, and without any value from Bluetooth when it is not.
// Whether the mode waits for the controller instead:
// knob_limit::opensAtControllerZero.
// Call it through resetSpeedForModeStart() (nimble.h), which holds the lock.
void startModeSpeed(bool knobInCharge);

// Helper functions for BLE state management
inline bool wasLastSpeedCommandFromBLE(bool andReset = false) {
    if (andReset) {
        bool temp = bleState.lastSpeedCommandWasFromBLE;
        bleState.lastSpeedCommandWasFromBLE = false;
        return temp;
    }
    return bleState.lastSpeedCommandWasFromBLE;
}

inline void resetLastSpeedCommandWasFromBLE() {
    bleState.lastSpeedCommandWasFromBLE = false;
}

inline bool hasActiveBLE() {
    return bleState.hasActiveConnection;
}

inline void setBLEConnectionStatus(bool isConnected) {
    bleState.hasActiveConnection = isConnected;
}

#endif  // OSSM_STATE_BLE_H
