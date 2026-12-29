#ifndef OSSM_SETUP_JOIN_H
#define OSSM_SETUP_JOIN_H

#include "WifiJoin.h"

// Joins a new network by the rules of WifiJoin: one that a person saves on the
// Wi-Fi setup page, or one that comes over Bluetooth. The driver holds the new
// network in its RAM until the OSSM is on it; until then the flash keeps the
// OSSM's own one, and that one comes back when the login fails or its page is
// left. One network at a time. While a mode is open or the OSSM homes, storing
// waits.
//
// Only the setup network's task calls these (pages/wifi.cpp), except where it
// says otherwise.
namespace setup_join {

// Once, when Wi-Fi starts.
void begin();

// Tries this network and waits for it, 34 seconds at most. True once the OSSM
// is on it. For a network that came over Bluetooth, which has a task of its own
// (communication/wifi_join.hpp).
bool join(const char *name, const char *password);

// Stores a network that was joined while the OSSM was in use, once it is not
// any more. Every pass of the button task.
void storeAtRest();

// Tries this network. Without a name it is the one the form shows, with a new
// password. False when there is no name to look for, no memory, or a network
// from Bluetooth that is being tried.
bool save(const char *name, const char *password);

// Answers a browser: Save, and its question how that went.
void answerSave();

// One step, in every pass of the task. True: the OSSM's screen has something
// new to say.
bool service();

// The setup page was left. A login ends with it, and the OSSM's own network is
// back when this returns.
void cancel();

// Wi-Fi is being reset with the OSSM's button, on the button's task: from now
// on nothing is brought back, and nothing new is tried.
void drop();

// The OSSM is trying a network, or forgetting them all. For any task.
bool running();

// The network it tries, else empty, and how the last login ended.
const char *network();
WifiJoin::Outcome outcome();

}  // namespace setup_join

#endif  // OSSM_SETUP_JOIN_H
