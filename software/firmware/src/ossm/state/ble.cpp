#include "ble.h"

#include "settings.h"

BLEState bleState;
app_speed::Limit appSpeedLimit;
std::atomic<uint32_t> speedUnreadSince{0};

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}

void startModeSpeed(bool knobInCharge) {
    settings.speed = 0;
    speedUnreadSince = 0;  // of the mode before; this one opens its page next
    settings.speedBLE = appSpeedLimit.atModeStart(knobInCharge);
    // Kept as a limit only: with the knob no longer in charge, the knob still
    // sets the speed until the app sends one.
    if (settings.speedBLE.has_value()) resetLastSpeedCommandWasFromBLE();
    // A mode entered over Bluetooth with the knob out of the speed path
    // starts stopped and under Bluetooth speed, not at whatever the knob is
    // turned to.
    if (bleState.startingUnderBluetoothSpeed) writeBleSpeed(0, true);
}
