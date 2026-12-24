#ifndef OSSM_WM_H
#define OSSM_WM_H

#include "WiFiManager.h"
#include "Arduino.h"

extern WiFiManager wm;

void initWM();
bool setWiFiCredentials(const String& ssid, const String& password);
bool connectWiFi();
// Without Wi-Fi for long enough to take a new network over Bluetooth
// (wifi_window::OfflineWait).
bool wifiCountsAsOffline();
// Starts that time again: with the first attempt after a start, and before a
// look for networks, which takes the OSSM off its own.
void restartOfflineWait();
// connectWiFi() is running, on whichever task.
bool wifiJoinRunning();
// Exit was chosen on the open setup page.
bool setupExitChosen();
String getWiFiStatus();
#if defined(RAD_HIL_VARIANT)
// Staging builds only, for the Test Rig (serial `wifileave`): leaves the
// access point the way a disconnect the Wi-Fi core does not retry does, so
// the keeper's request can be watched on a machine.
void wifiLeaveForTest();
#endif

#endif  // OSSM_WM_H
