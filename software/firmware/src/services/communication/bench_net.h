#pragma once

// Bench only, never merged. What a connection to the broker does to the other
// tasks: how long the idle task of each core, the Bluetooth host, the HAT
// reader and the motor safety monitor go without a turn while it is made.
#include <mqtt_client.h>

enum class BenchNet { Idle0, Idle1, Host, ReaderLoop, ReaderPublish, Monitor, Count };

void benchNetMark(BenchNet who);                      // that task had a turn
void benchNetRegister(esp_mqtt_client_handle_t client);  // every connection is measured
// `benchlink`: one reconnect on purpose. `benchlend`: the same, and a task of
// high priority waits for the client's lock meanwhile, which lends the
// client's task that priority until the connection is up.
bool benchNetCommand(const char *command);
