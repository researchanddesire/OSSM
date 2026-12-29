#pragma once

// Bench only, never merged. The OSSM's own update check and install, with an offer handed over on USB in place of the
// dashboard's answer, and with the loaded file thrown away. Over USB:
//   o                forgets the offer: the dashboard's own answer counts
//   o <piece>        adds a piece to it
//   oo               its length and checksum
//   write <address> <size>   (hexadecimal) the next load writes the file into the second program slot, if the slot starts
//                    there and the file fits into that size. Name only what has been saved. It never becomes the slot to start
//   real <address>   (hexadecimal) the next load is a whole update: its file lies in the flash there, the second program slot
//                    becomes the one to start, and the OSSM restarts. 0 takes it back
//   starts           which slot runs, which one starts next, and what the loader knows about both
//   offline          emulator only: the check asks nobody, the offer handed over is the answer
//   away             as if the OSSM had been without Wi-Fi for a minute, until it is online again
//   portal <GET|POST> <path>   the OSSM asks its own setup page
//   portal save      the OSSM fills in the form with the network it knows already
// The answers are lines that start with RAD_BENCH_.
#include <WString.h>
#include <cstdint>
namespace firmware { struct Decision; }

bool benchLoadCommand(const char *command);
// Every way into a home ends here (state/machine.h).
void benchHomeRefused();

// Called by the update task (utils/update.cpp), and in postCheck() with the dashboard's answer.
void benchCheckBegin();
void benchCheckHalf();      // the connection is closed, the signature comes next
void benchCheckEnd();

// Called by the install task.
void benchBegin(const firmware::Decision &decision);
void benchPassed();
bool benchEnd();            // true after a load that was right
void benchRestarts();       // after `real`: reports, and restarts as an update does
// Reports the load. It leaves the scope before the TLS session does, so what MQTT takes on its way back isn't counted.
struct BenchUntilHere { ~BenchUntilHere(); };

// Called by the task of the setup page when it ends.
void benchPortalEnds();
