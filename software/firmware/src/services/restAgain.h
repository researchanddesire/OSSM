#ifndef OSSM_SERVICES_REST_AGAIN_H
#define OSSM_SERVICES_REST_AGAIN_H

// The OSSM rests after a start that nobody asked for (menu.restarted), and
// only its own button starts the home. A restart by software doesn't get past
// that: whoever asks for it over Bluetooth can't see the machine. So the next
// start rests again, whichever command it was: Restart from a remote or an
// app, a new name, a click on the error page.
//
// Switching the OSSM off and on is somebody at the machine, and stays the way
// out. That is why the word for it stands in memory that a restart by software
// keeps and a power cut doesn't. It costs no flash write and needs no room.
//
// The same file for every reason to rest.
namespace restAgain {

// First thing in setup(), before anybody asks. Takes the word and clears it.
void begin();

// This start follows a restart by software out of a rest.
bool rested();

// The OSSM rests in this start, until a home is done.
void rest();
void homed();

}  // namespace restAgain

#endif  // OSSM_SERVICES_REST_AGAIN_H
