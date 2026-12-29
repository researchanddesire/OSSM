#ifndef OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_PAIRING_H

#include <Arduino.h>

#include "pairing_session.h"

// Linking this OSSM to a dashboard account: the pairing window behind the
// menu's Pairing entry, the sign-in after a start, and what the dashboard
// last said about the owner. docs/pairing.md describes how it fits together.
namespace pages {

// State-machine actions.
void checkPairing();        // opens a window: "Getting a code..."
void failPairing();         // the window has ended without an owner
void failPairingOffline();  // there was no Wi-Fi to open one with
void drawPairingSuccess();

// The guard of PairingEnded: a window that somebody has left, or opened anew
// since, must not end the one on the screen.
bool isCurrentPairingWindow(uint32_t window);

// Whether a pairing page is on the screen, or could be opened.
pairing_session::Place pairingPlace();
// How far the newest window has got.
pairing_session::Phase pairingPhase();
// The code on the screen, empty when there is none.
String pairingCodeOnScreen();
// An app has claimed the code: ask the dashboard now instead of at the next
// question. Nothing happens when no code is up.
void requestPairingCheck();
// ";phase;detail;expiresIn" for the Bluetooth pairing characteristic.
void appendPairingFields(String &info);

// Reads the dashboard's last answer from flash. Call before Bluetooth starts:
// whether a client may change the Wi-Fi network depends on it.
void loadStoredPairing();
// The dashboard's last answer was that this OSSM has an owner.
bool isOssmPaired();
// Whether what the machine does is worth sending: false only for an OSSM that
// clearly has no owner.
bool mayHaveOwner();

// How often the dashboard has said since the start that this OSSM has no owner.
// Whatever was counted before the last time belongs to nobody who comes after.
uint32_t timesWithoutOwner();

// Schedules the sign-in with the dashboard and, once that is over, MQTT. Call
// once, when the boot homing run has ended.
void startSignIn();

// What the dashboard has answered while the OSSM was in use is written to flash
// when it rests. On every pass of the button's task.
void storeAtRest();

}  // namespace pages

#endif  // OSSM_PAGES_PAIRING_H
