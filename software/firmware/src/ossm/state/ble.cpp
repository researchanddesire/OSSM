#include "ble.h"

#include "command/commands.hpp"
#include "settings.h"

BLEState bleState;
app_speed::Limit appSpeedLimit;

void writeBleSpeed(float value, bool selectBleSource) {
    settings.speedBLE = value;
    if (selectBleSource) bleState.lastSpeedCommandWasFromBLE = true;
}

void noteAppCommand(uint16_t connection, const std::string &command, bool knobInCharge) {
    if (command == "go:menu") appSpeedLimit.stopRequested(connection);
    if (command.rfind("set:speed:", 0) != 0) return;
    // A value the parser refuses changes nothing. It reads as 0 here.
    const auto speed = commandFromString(command.c_str());
    if (speed.command == Commands::setSpeed) appSpeedLimit.set(connection, speed.value, knobInCharge);
}

void startModeSpeed(bool knobInCharge) {
    settings.speed = 0;
    settings.speedBLE = appSpeedLimit.atModeStart(knobInCharge);
    // Kept as a limit only: with the knob no longer in charge, the knob still
    // sets the speed until the app sends one.
    if (settings.speedBLE.has_value()) resetLastSpeedCommandWasFromBLE();
    // A mode entered over Bluetooth with the knob out of the speed path
    // starts stopped and under Bluetooth speed, not at whatever the knob is
    // turned to.
    if (bleState.startingUnderBluetoothSpeed) writeBleSpeed(0, true);
}
