#ifndef OSSM_SETUP_JOIN_H
#define OSSM_SETUP_JOIN_H

#include "WifiJoin.h"

// Joins the network that a person saves on the Wi-Fi setup page, by the rules
// of WifiJoin. The driver holds the new network in its RAM until the OSSM is
// on it; until then the flash keeps the OSSM's own one, and that one comes
// back when the login fails or its page is left.
//
// Only the setup network's task calls these (pages/wifi.cpp), except where it
// says otherwise.
namespace setup_join {

// Once, when Wi-Fi starts.
void begin();

// Tries this network. Without a name it is the one the form shows, with a new
// password. False when there is no name to look for, or no memory.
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
// on nothing is brought back.
void drop();

// The OSSM is trying a network. For any task.
bool running();

// The network it tries, else empty, and how the last login ended.
const char *network();
WifiJoin::Outcome outcome();

}  // namespace setup_join

#endif  // OSSM_SETUP_JOIN_H
