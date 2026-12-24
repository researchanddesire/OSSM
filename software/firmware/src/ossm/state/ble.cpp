#include "ble.h"

#include "knob_limit.h"
#include "services/knobLimit.h"
#include "settings.h"

BLEState bleState;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}

void startModeSpeed(bool knobInCharge) {
    settings.speed = 0;
    settings.speedBLE = std::nullopt;
    if (knob_limit::opensAtControllerZero(bleState.startingUnderBluetoothSpeed, knobInCharge, knobLimit::handHolds()))
        writeBleSpeed(0, true);
}
