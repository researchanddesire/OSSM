#pragma once

#include <mqtt_client.h>

// Saved patterns the dashboard keeps up to date over Wi-Fi. The rules are in
// lib/OSSMLogic/src/pattern_link.h; this connects them to the broker session,
// the main menu and the saved patterns.
//
// Nothing here can move the machine. A pattern is stored through the state
// machine's own save, which exists only in the main menu and only at
// standstill, and storing one neither selects it nor starts it.

// Adds this module's event handlers to a new client, before it starts.
void patternSyncRegister(esp_mqtt_client_handle_t client);

// The main menu's loop runs, so a pattern may be stored now. Light: called on
// every pass.
void patternSyncMenuProgress();

// A slot was saved, from the phone or from the dashboard.
void patternSyncSlotsChanged();
