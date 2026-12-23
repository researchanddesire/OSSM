#pragma once

// Bench only, never merged. What a connection to the broker does to the other
// tasks: how long the idle task of each core, the Bluetooth host, the HAT
// reader and the motor safety monitor go without a turn while it is made.
#include <mqtt_client.h>

enum class BenchNet { Idle0, Idle1, Host, HostTimer, ReaderLoop, ReaderPublish, Monitor, Count };

void benchNetMark(BenchNet who);                      // that task had a turn
void benchNetRegister(esp_mqtt_client_handle_t client);  // every connection is measured
// `benchlink`: one reconnect on purpose. `benchlend`: the same, and a task of
// high priority waits for the client's lock meanwhile, which lends the
// client's task that priority until the connection is up. `benchpin` and
// `benchfree`: the client's task is fixed to core 0 in the next connections, or
// not. `benchwatchoff` and `benchwatchon`: the motor monitor leaves a lent
// priority alone, or takes it back.
bool benchNetCommand(const char *command);
extern volatile bool benchNetWatchOff;
// The motor monitor took a loan back. `benchlend0` lends while the client's
// task computes on core 0, `benchlend` on core 1 (or on the core it is fixed to).
void benchNetTakenBack(unsigned lent);
// The same numbers for the other encrypted connection, the pairing check with
// the dashboard. The first one after a start is measured as it comes;
// `benchround` makes one more, with the broker's connection put aside for it as
// the pairing page does.
void benchRoundBegins();
void benchRoundEnds(int status);
namespace pages { void benchPairingRound(); }  // ossm/pages/pairing.cpp
