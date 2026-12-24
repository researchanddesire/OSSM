#ifndef OSSM_STATE_BLE_H
#define OSSM_STATE_BLE_H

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

// The speed every mode opens with: 0, and nothing left of what a controller
// asked for. Whether the knob is the speed from there or the mode waits for
// the controller: knob_limit::opensAtControllerZero.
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
