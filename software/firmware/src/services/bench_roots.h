#pragma once

// Bench only, never merged. How the MQTT client judges a server's certificate, and what that costs it. Over USB:
//   trust <0..3>   from the next connection on: 0 the one root of 1.0.81, 1 that one and the new root,
//                  2 the firmware's list of roots, 3 that list with the fast key exchange groups first
//   broker         ONE connection to the broker: starts it, says what it cost, and ends it again 2 s later
//   demo <1..3>    connects to a public test page with the client's settings and without a login or a last will:
//                  1 and 2 DigiCert's new roots (RSA, elliptic curve), 3 Google's (its chain is all elliptic curve)
// The answers are lines that start with RAD_BENCH_BROKER and RAD_BENCH_DEMO. Between the commands no connection to the broker is
// open and none is tried: after its first one (made by the firmware itself, once after the start) and after every `broker`, answered
// or failed, the client is paused, and RAD_BENCH_HELD says so.
// This image never homes and never lets the motor go. The home of the start ends in the menu, and so does every home that is
// asked for: with the line RAD_BENCH_HOME refused.
#include <mqtt_client.h>

bool benchRootsCommand(const char *command);
void benchTrust(esp_mqtt_client_config_t &config);
void benchNewClient();       // in mqtt.cpp: throws the paused client away and lets the firmware make a new one. A client keeps the list
                             // of roots on its connection for good, even when it is given one root later.
void benchBrokerBegins();    // in the client's task, right before it connects
void benchBrokerUp();        // in the client's task, once the broker has answered
void benchBrokerFailed(esp_mqtt_event_handle_t event);  // nullptr: closed without a reason
void benchHomeRefused();
