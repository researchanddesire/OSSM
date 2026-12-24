#pragma once

// Bench only, never merged. How the MQTT client judges a server's certificate, and what that costs it. Over USB:
//   trust <0..3>   from the next connection on: 0 the one root of 1.0.81, 1 that one and the new root,
//                  2 the firmware's list of roots, 3 that list with the fast key exchange groups first
//   broker         ends the broker's session and starts it again
//   demo <1..3>    connects to a public test page with the client's settings and without a login or a last will:
//                  1 and 2 DigiCert's new roots (RSA, elliptic curve), 3 Google's (its chain is all elliptic curve)
// The answers are lines that start with RAD_BENCH_BROKER and RAD_BENCH_DEMO.
// This image starts in the menu. A home that is asked for ends there as well, with the line RAD_BENCH_HOME refused.
#include <mqtt_client.h>

bool benchRootsCommand(const char *command);
void benchTrust(esp_mqtt_client_config_t &config);
bool benchConfigureAgain();  // once after `broker`
void benchBrokerBegins();    // in the client's task, right before it connects
void benchBrokerUp();        // in the client's task, once the broker has answered
void benchBrokerFailed(esp_mqtt_event_handle_t event);
void benchHomeRefused();
