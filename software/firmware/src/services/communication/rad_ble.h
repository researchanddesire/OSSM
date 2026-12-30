#pragma once

#include <RadBle.h>

extern radble::Server radBleServer;

bool initRadBle(NimBLEServer* server);

// An app is sending an update over Bluetooth. The machine is stopped and
// waits in the menu, so its state does not tell.
bool bluetoothUpdateRunning();
