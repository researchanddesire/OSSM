#pragma once
// Bench only, never merged (rad-app#3688). One image that counts plays and
// serves Bluetooth as this branch does and as staging does, so that both are
// measured in one build and one session. Its message server is a stand-in on
// the test bench's PC: the PC calls the OSSM, and the OSSM's client does its
// usual encrypted handshake on that connection. Nothing of a play leaves the
// bench, and the stand-in gets a made-up login.
#include <cstdint>

namespace bench_report {
extern volatile bool oldLoop;     // `benchloop old`: looks 1,000 times a second
extern volatile bool oldReports;  // `benchreport old`: 30 messages a second
extern volatile bool paired;      // `benchpaired on`

constexpr char server[] = "mqtts://192.0.2.1";  // an address that exists nowhere
constexpr uint16_t port = 8883;
constexpr char identity[] = "bench";
extern const char rootCa[];

bool command(const char *line);         // one line from the USB console
void commandCame(const char *command);  // a client's message arrived
void speedWritten();                    // and its Speed is in force
void stopInHand();                      // its Stop holds the motion lock
}  // namespace bench_report
