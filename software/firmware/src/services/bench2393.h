#pragma once

// Bench only, never merged. A small message server on the board itself stands in
// for the real one, so that the OSSM's client, the rules for patterns and the
// storage run as they do for a customer, without the real server, the real
// dashboard or this OSSM's real login. What the OSSM publishes about its
// patterns goes to the USB console, and the console puts messages in.
namespace bench2393 {
// Any well-formed values: they exist only in this build.
constexpr char secret[] = "AAECAwQFBgcICQoLDA0ODxAREhMUFRYXGBkaGxwdHh8";
constexpr char login[] = "ossm-00000000-0000-4000-8000-000000002393";
constexpr char server[] = "mqtt://127.0.0.1";
constexpr char dashboard[] = "https://127.0.0.1";
constexpr unsigned short port = 1883;

void begin();                      // before the client starts
bool command(const char *command);  // true when the line was one of ours
}
