#pragma once

#include <RadBle.h>

extern radble::Server radBleServer;

bool initRadBle(NimBLEServer* server);

// An app is sending an update over Bluetooth. The machine is stopped and
// waits in the menu, so its state does not tell.
bool bluetoothUpdateRunning();

// The state that decides what a command from outside RAD BLE may do. While a
// client writes an update directly over Bluetooth the OSSM counts as
// installing it, whatever page it shows. RAD BLE refuses its own requests then.
String stateForLegacyCommands();
