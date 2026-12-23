// State JSON contract for the BLE state characteristic and MQTT telemetry.
// The base keys must stay identical to test_mqtt_payload (dashboard schema);
// the optional keys (error, pairingCode, isPaired) are BLE hints for the RADR
// and must be absent unless set.
#include <ArduinoFake.h>
#include <ArduinoJson.h>
#include <unity.h>

#include "ossm/state_json.hpp"

void setUp() {}
void tearDown() {}

static StateJsonInput baseInput() {
    StateJsonInput in;
    in.timestamp = 12345;
    in.state = "menu.idle";
    in.speed = 10;
    in.stroke = 20;
    in.sensation = 30;
    in.depth = 40;
    in.buffer = 50;
    in.pattern = 2;
    in.position = 12.5f;
    in.sessionId = "0f1e2d3c-0000-4000-8000-000000000000";
    return in;
}

static JsonDocument parse(const String& json) {
    JsonDocument doc;
    TEST_ASSERT_TRUE(deserializeJson(doc, json.c_str()) == DeserializationError::Ok);
    return doc;
}

void test_base_payload_has_exact_keys() {
    JsonDocument doc = parse(buildStateJson(baseInput()));
    const char* expected[] = {"timestamp", "state",   "speed",    "stroke",
                              "sensation", "depth",   "buffer",   "pattern",
                              "position",  "sessionId", "firmwareProvenanceId"};
    for (const char* key : expected) {
        TEST_ASSERT_TRUE_MESSAGE(doc[key].is<JsonVariant>(), key);
    }
    TEST_ASSERT_EQUAL(11, doc.as<JsonObject>().size());
    TEST_ASSERT_FALSE(doc["error"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["pairingCode"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["isPaired"].is<JsonVariant>());
}

void test_base_values_round_trip() {
    JsonDocument doc = parse(buildStateJson(baseInput()));
    TEST_ASSERT_EQUAL(12345, doc["timestamp"].as<long>());
    TEST_ASSERT_EQUAL_STRING("menu.idle", doc["state"].as<const char*>());
    TEST_ASSERT_EQUAL(10, doc["speed"].as<int>());
    TEST_ASSERT_EQUAL(2, doc["pattern"].as<int>());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 12.5f, doc["position"].as<float>());
}

void test_error_is_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "update.failed";
    in.error = "low-memory";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("update.failed", doc["state"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("low-memory", doc["error"].as<const char*>());
    TEST_ASSERT_EQUAL(12, doc.as<JsonObject>().size());
}

void test_pairing_fields_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "pairing.idle";
    in.pairingCode = "ABC123";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("ABC123", doc["pairingCode"].as<const char*>());
    TEST_ASSERT_FALSE(doc["isPaired"].is<JsonVariant>());

    in.isPaired = true;
    doc = parse(buildStateJson(in));
    TEST_ASSERT_TRUE(doc["isPaired"].as<bool>());
}

void test_mqtt_payload_leaves_out_the_pairing_code() {
    // MQTT telemetry (stroke_engine.cpp) builds without the pairing code; the
    // Bluetooth state keeps it.
    StateJsonInput in = baseInput();
    in.state = "pairing.idle";
    in.pairingCode = "ABC123";
    in.isPaired = true;
    JsonDocument doc = parse(buildStateJson(in, false));
    TEST_ASSERT_FALSE(doc["pairingCode"].is<JsonVariant>());
    TEST_ASSERT_TRUE(doc["isPaired"].as<bool>());
    TEST_ASSERT_EQUAL(12, doc.as<JsonObject>().size());

    doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("ABC123", doc["pairingCode"].as<const char*>());
}

void test_target_version_reported_when_set() {
    StateJsonInput in = baseInput();
    in.state = "update.available";
    in.targetVersion = "1.0.58";
    JsonDocument doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("1.0.58", doc["targetVersion"].as<const char*>());
    in.targetVersion = "";
    doc = parse(buildStateJson(in));
    TEST_ASSERT_FALSE(doc["targetVersion"].is<JsonVariant>());
}

void test_force_limit_reported_only_with_a_hat() {
    StateJsonInput in = baseInput();
    in.force = 30;
    JsonDocument doc = parse(buildStateJson(in));
    // No HAT: the payload is exactly what it was, for every older consumer.
    TEST_ASSERT_FALSE(doc["hat"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["force"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["stiffness"].is<JsonVariant>());

    in.hat = true;
    in.stiffness = 40;
    doc = parse(buildStateJson(in));
    TEST_ASSERT_TRUE(doc["hat"].as<bool>());
    TEST_ASSERT_EQUAL(30, doc["force"].as<int>());
    TEST_ASSERT_EQUAL(40, doc["stiffness"].as<int>());
    // The drive guard's keys only when they say something.
    TEST_ASSERT_FALSE(doc["tempC"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["guard"].is<JsonVariant>());
    TEST_ASSERT_FALSE(doc["alarm"].is<JsonVariant>());
    in.tempC = 41;
    in.guard = "ok";
    doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL(41, doc["tempC"].as<int>());
    TEST_ASSERT_FALSE(doc["guard"].is<JsonVariant>());
    in.guard = "derating";
    in.alarm = 0x15;
    doc = parse(buildStateJson(in));
    TEST_ASSERT_EQUAL_STRING("derating", doc["guard"].as<const char*>());
    TEST_ASSERT_EQUAL(0x15, doc["alarm"].as<int>());
}

// What a Bluetooth reader gets: the RAD BLE library adds its own keys, here
// at their longest (Server::stateSnapshotJson; a lease lasts 30 s at most).
static size_t bluetoothBytes(const String& json) {
    JsonDocument doc = parse(json);
    doc["v"] = 1;
    doc["sequence"] = 4294967295UL;
    doc["uptimeMs"] = 4294967295UL;
    doc["activeOperation"] = "";
    doc["lease"]["active"] = true;
    doc["lease"]["expiresInMs"] = 30000;
    TEST_ASSERT_LESS_OR_EQUAL(kStateLibraryBytes, measureJson(doc) - json.length());
    return measureJson(doc);
}

// Every number at its longest, a paired OSSM, and all that the drive guard
// can say.
static StateJsonInput longestInput() {
    StateJsonInput in = baseInput();
    in.timestamp = 4294967295UL;
    in.state = "simplePenetration.preflight";
    in.speed = in.stroke = in.sensation = in.depth = in.buffer = 100;
    in.position = -1234.56f;
    in.firmwareProvenanceId = "0123456789012345678901234567890123456789012";
    in.isPaired = true;
    in.hat = true;
    in.force = 100;
    in.tempC = 100;
    in.guard = "lowSupply";
    in.alarm = 0x15;
    return in;
}

void test_the_drive_guard_is_always_told_while_playing() {
    StateJsonInput in = longestInput();
    in.stiffness = 100;
    const String json = buildStateJson(in);
    TEST_ASSERT_LESS_OR_EQUAL(kStateMessageBytes, bluetoothBytes(json));
    const JsonDocument doc = parse(json);
    TEST_ASSERT_EQUAL(100, doc["force"].as<int>());
    TEST_ASSERT_EQUAL(100, doc["stiffness"].as<int>());
    TEST_ASSERT_EQUAL(100, doc["tempC"].as<int>());
    TEST_ASSERT_EQUAL_STRING("lowSupply", doc["guard"].as<const char*>());
    TEST_ASSERT_EQUAL(0x15, doc["alarm"].as<int>());
}

// An update from the remote that fails on a weak supply: the remote has to
// see the error, so the temperature and the alarm's number give way.
void test_a_failed_update_reaches_the_remote_on_a_weak_supply() {
    StateJsonInput in = longestInput();
    in.error = "update_failed";
    in.targetVersion = "10.20.300";
    const String json = buildStateJson(in);
    TEST_ASSERT_LESS_OR_EQUAL(kStateMessageBytes, bluetoothBytes(json));
    const JsonDocument doc = parse(json);
    TEST_ASSERT_EQUAL_STRING("update_failed", doc["error"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("10.20.300", doc["targetVersion"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("lowSupply", doc["guard"].as<const char*>());
    TEST_ASSERT_FALSE(doc["tempC"].is<JsonVariantConst>());
    TEST_ASSERT_FALSE(doc["alarm"].is<JsonVariantConst>());
}

void test_longest_payload_still_fits() {
    StateJsonInput in = longestInput();
    in.stiffness = 100;
    in.error = "update_failed";
    in.pairingCode = "ABC123";
    in.targetVersion = "10.20.300";
    const String json = buildStateJson(in);
    TEST_ASSERT_LESS_OR_EQUAL(kStateMessageBytes, bluetoothBytes(json));
    // Everything a remote had before the drive guard is still there.
    const JsonDocument doc = parse(json);
    TEST_ASSERT_EQUAL_STRING("simplePenetration.preflight", doc["state"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("update_failed", doc["error"].as<const char*>());
    TEST_ASSERT_EQUAL_STRING("ABC123", doc["pairingCode"].as<const char*>());
    TEST_ASSERT_TRUE(doc["isPaired"].as<bool>());
    TEST_ASSERT_EQUAL_STRING("10.20.300", doc["targetVersion"].as<const char*>());
    TEST_ASSERT_TRUE(doc["hat"].as<bool>());
    TEST_ASSERT_EQUAL(100, doc["force"].as<int>());
}

int main(int argc, char** argv) {
    UNITY_BEGIN();
    RUN_TEST(test_base_payload_has_exact_keys);
    RUN_TEST(test_base_values_round_trip);
    RUN_TEST(test_error_is_reported_when_set);
    RUN_TEST(test_pairing_fields_reported_when_set);
    RUN_TEST(test_mqtt_payload_leaves_out_the_pairing_code);
    RUN_TEST(test_target_version_reported_when_set);
    RUN_TEST(test_force_limit_reported_only_with_a_hat);
    RUN_TEST(test_the_drive_guard_is_always_told_while_playing);
    RUN_TEST(test_a_failed_update_reaches_the_remote_on_a_weak_supply);
    RUN_TEST(test_longest_payload_still_fits);
    return UNITY_END();
}
