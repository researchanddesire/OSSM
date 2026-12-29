#ifndef OSSM_STATE_JSON_HPP
#define OSSM_STATE_JSON_HPP

#include <Arduino.h>
#include <ArduinoJson.h>

#include <climits>
#include <cstring>

// Builder for the state payload shared by MQTT telemetry and the BLE state
// characteristic. Kept free of hardware includes so it is unit-tested
// natively (test/test_state_json). The base keys are a contract with the
// dashboard telemetry schema; the optional keys are BLE-only hints for the
// RADR and are omitted when unset.
//
// Serialized with ArduinoJson rather than String concatenation: long
// Arduino String "+" chains were seen emitting a doubled comma on hardware
// (2026-09-09), which breaks every consumer of this payload.
struct StateJsonInput {
    unsigned long timestamp = 0;
    String state;
    int speed = 0;
    int stroke = 0;
    int sensation = 0;
    int depth = 0;
    int buffer = 0;
    int pattern = 0;
    float position = 0.0f;
    String sessionId;
    String firmwareProvenanceId;  // may be empty; always emitted (dashboard contract)
    // optional
    String error;
    String pairingCode;
    bool isPaired = false;
    String targetVersion;
    // An OSSM HAT answers: the machine can limit force. `force` is the
    // Force Limit, 0-100 % (100 = off), and is only sent with a HAT.
    bool hat = false;
    int force = 100;
    // Stiffness, 0-100 (100 = the drive's own gains), sent with `force`.
    // Left out in an image without the setting (hat_features.h).
    int stiffness = INT32_MIN;
    // The drive guard (services/driveGuard.h), sent with `force`: the
    // servo's temperature in whole degrees (left out while unknown), what
    // the guard is doing (`guard`, left out when "ok") and a servo alarm
    // code (left out when 0; text in the motor.health sensor).
    int tempC = INT32_MIN;
    const char *guard = nullptr;
    int alarm = 0;
};

// A Bluetooth reader gets this text together with the RAD BLE library's own
// keys (v, sequence, uptimeMs, activeOperation, lease) in one message. Above
// kStateMessageBytes the library stores and sends nothing at all, so a remote
// would go on showing the state before. The log then says "state not sent",
// once for each new longest text.
constexpr size_t kStateMessageBytes = 509;
constexpr size_t kStateLibraryBytes = 118;  // its keys at their longest, 3 to spare
constexpr size_t kStateMaxBytes = kStateMessageBytes - kStateLibraryBytes;

// includePairingCode false leaves `pairingCode` out: MQTT telemetry does not
// carry it, only the Bluetooth state the remote shows it from.
inline String buildStateJson(const StateJsonInput& in,
                             bool includePairingCode = true) {
    JsonDocument doc;
    doc["timestamp"] = in.timestamp;
    doc["state"] = in.state;
    doc["speed"] = in.speed;
    doc["stroke"] = in.stroke;
    doc["sensation"] = in.sensation;
    doc["depth"] = in.depth;
    doc["buffer"] = in.buffer;
    doc["pattern"] = in.pattern;
    doc["position"] = serialized(String(in.position, 2));
    doc["sessionId"] = in.sessionId;
    doc["firmwareProvenanceId"] = in.firmwareProvenanceId;
    if (in.error.length() > 0) doc["error"] = in.error;
    if (includePairingCode && in.pairingCode.length() > 0)
        doc["pairingCode"] = in.pairingCode;
    if (in.isPaired) doc["isPaired"] = true;
    if (in.targetVersion.length() > 0) doc["targetVersion"] = in.targetVersion;
    if (in.hat) {
        doc["hat"] = true;
        doc["force"] = in.force;
        if (in.stiffness != INT32_MIN) doc["stiffness"] = in.stiffness;
        if (in.tempC != INT32_MIN) doc["tempC"] = in.tempC;
        if (in.guard != nullptr && strcmp(in.guard, "ok") != 0) doc["guard"] = in.guard;
        if (in.alarm != 0) doc["alarm"] = in.alarm;
    }
    // Fixed buffer: serializing straight into an Arduino String needs
    // Print::write, which the native test harness's String lacks.
    char out[512];
    size_t length = serializeJson(doc, out, sizeof(out));
    // With an error, an update's version or a pairing code the text can get
    // too long. These keys give way then, the least needed one first: a
    // client still gets them from motor.health and the settings.
    for (const char *key : {"tempC", "stiffness", "alarm", "guard"}) {
        if (length <= kStateMaxBytes) break;
        doc.remove(key);
        length = serializeJson(doc, out, sizeof(out));
    }
    return String(out);
}

#endif  // OSSM_STATE_JSON_HPP
