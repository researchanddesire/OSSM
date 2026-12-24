#include "ble.h"

#include "knob_limit.h"
#include "services/knobLimit.h"
#include "settings.h"

BLEState bleState;
app_speed::Limit appSpeedLimit;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}

void startModeSpeed(bool knobInCharge) {
    settings.speed = 0;
    settings.speedBLE = appSpeedLimit.atModeStart(knobInCharge);
    // Kept as a limit only: with the knob no longer in charge, the knob still
    // sets the speed until the app sends one.
    if (settings.speedBLE.has_value()) resetLastSpeedCommandWasFromBLE();
    if (knob_limit::opensAtControllerZero(bleState.startingUnderBluetoothSpeed, knobInCharge, knobLimit::handHolds()))
        writeBleSpeed(0, true);
}
