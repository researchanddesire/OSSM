#ifndef OSSM_WM_H
#define OSSM_WM_H

#include "WiFiManager.h"
#include "Arduino.h"

extern WiFiManager wm;

void initWM();
// Connects to this network and waits for it, 10 seconds at most. The Wi-Fi
// driver stores it; the OSSM keeps no copy of its own.
bool connectWiFi(const String& ssid, const String& password);
// Reset Wi-Fi: nothing of any network stays stored.
void forgetWiFi();
// Without Wi-Fi for long enough to take a new network over Bluetooth
// (wifi_window::OfflineWait).
bool wifiCountsAsOffline();
// Starts that time again: with the first attempt after a start, and before a
// look for networks, which takes the OSSM off its own.
void restartOfflineWait();
// A network is being tried, for the setup page or over Bluetooth, on whichever
// task.
bool wifiJoinRunning();
// The setup page has closed without a new network: connects to the stored one
// now, not only when the keeper asks (wifi_keeper.h).
void lookForOwnNetwork();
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
