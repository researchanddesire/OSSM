#include "ble.h"

#include "settings.h"

BLEState bleState;
app_speed::Limit appSpeedLimit;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}

void startModeSpeed(bool knobInCharge, bool atControllerZero) {
    settings.speed = 0;
    settings.speedBLE = appSpeedLimit.atModeStart(knobInCharge);
    // Kept as a limit only: with the knob no longer in charge, the knob still
    // sets the speed until the app sends one.
    if (settings.speedBLE.has_value()) resetLastSpeedCommandWasFromBLE();
    // A mode entered over Bluetooth with the knob out of the speed path
    // starts stopped and under Bluetooth speed, not at whatever the knob is
    // turned to. So does one that waited for the knob because a hand had
    // turned it down.
    if (bleState.startingUnderBluetoothSpeed || atControllerZero) writeBleSpeed(0, true);
}
