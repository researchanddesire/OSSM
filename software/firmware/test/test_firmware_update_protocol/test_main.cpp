#include <unity.h>

#include <functional>

#include "FirmwareProvenance.h"
#include "FirmwareUpdateProtocol.h"
#include "RefusedUpdate.h"

namespace {

const char *VALID_RESPONSE = R"json({
  "protocolVersion": 1,
  "shouldUpdate": true,
  "updateAvailable": true,
  "reason": "update-available",
  "reportedTrack": "main",
  "assignedTrack": "staging",
  "trackChanged": true,
  "firmwareOrigin": "official",
  "currentProvenance": "current.jws.token",
  "currentVersion": "1.0.34",
  "targetVersion": "1.0.35",
  "nextHopVersion": "1.0.35",
  "update": {
    "provenance": "target.jws.token",
    "releaseId": "00000000-0000-4000-8000-000000000001",
    "buildSha": "0123456789abcdef0123456789abcdef01234567",
    "kind": "firmware",
    "publishedAt": "2026-07-16T00:00:00.000Z",
    "artifacts": [
      {
        "role": "application",
        "url": "https://meuaxbjzqrszxdvmacug.supabase.co/storage/v1/object/public/ossm-firmware/releases/1.0.35/0123456789abcdef/firmware.bin",
        "sha256": "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa",
        "sizeBytes": 1024,
        "installOrder": 1
      }
    ]
  },
  "nextCheckSeconds": 60
})json";

std::string mutateResponse(
    const std::function<void(JsonDocument &)> &mutation) {
    JsonDocument document;
    deserializeJson(document, VALID_RESPONSE);
    mutation(document);
    std::string payload;
    serializeJson(document, payload);
    return payload;
}

firmware::DeviceReport matchingReport() {
    return {
        .deviceType = "ossm",
        .deviceId = "AA:BB:CC:DD:EE:FF",
        .reportedTrack = "main",
        .currentVersion = "1.0.34",
        .currentBuild = "fedcba9876543210",
    };
}

void test_serializes_version_identity_and_hardware_fields() {
    firmware::DeviceReport report{
        .deviceType = "ossm",
        .deviceId = "AA:BB:CC:DD:EE:FF",
        .reportedTrack = "main",
        .currentVersion = "1.0.34",
        .currentBuild = "0123456789abcdef",
        .firmwareHash =
            "bbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbbb",
        .provenanceCapability = 1,
        .firmwareProvenance = "current.jws.token",
        .chip = "ESP32-D0WDQ6",
        .chipRevision = 0,
        .chipCores = 2,
        .hardwareRevision = "ossm-v1",
        .flashSizeBytes = 4194304,
        .psramSizeBytes = 0,
        .otaSlotSizeBytes = 1966080,
        .partitionLayout = "ossm-ota-v1",
    };
    JsonDocument parsed;
    deserializeJson(parsed, firmware::serializeReport(report));
    TEST_ASSERT_EQUAL_INT(1, parsed["protocolVersion"]);
    TEST_ASSERT_EQUAL_STRING("ossm", parsed["deviceType"]);
    TEST_ASSERT_EQUAL_STRING("AA:BB:CC:DD:EE:FF", parsed["deviceId"]);
    TEST_ASSERT_EQUAL_STRING("main", parsed["reportedTrack"]);
    TEST_ASSERT_EQUAL_INT(1, parsed["provenanceCapability"]);
    TEST_ASSERT_EQUAL_STRING("current.jws.token",
                             parsed["firmwareProvenance"]);
    TEST_ASSERT_EQUAL_STRING("1.0.34", parsed["currentVersion"]);
    TEST_ASSERT_EQUAL_STRING("0123456789abcdef", parsed["currentBuild"]);
    TEST_ASSERT_EQUAL_STRING(report.firmwareHash.c_str(), parsed["firmwareHash"]);
    TEST_ASSERT_EQUAL_UINT32(0, parsed["chipRevision"]);
    TEST_ASSERT_EQUAL_UINT32(2, parsed["chipCores"]);
    TEST_ASSERT_EQUAL_UINT32(4194304, parsed["flashSizeBytes"]);
    TEST_ASSERT_EQUAL_UINT32(0, parsed["psramSizeBytes"]);
    TEST_ASSERT_EQUAL_UINT32(1966080, parsed["otaSlotSizeBytes"]);
    TEST_ASSERT_EQUAL_STRING("ossm-ota-v1", parsed["partitionLayout"]);

    report.otaSlotSizeBytes = 0;
    report.chipCores = 0;
    JsonDocument withoutOtaSlot;
    deserializeJson(withoutOtaSlot, firmware::serializeReport(report));
    TEST_ASSERT_TRUE(withoutOtaSlot["otaSlotSizeBytes"].isNull());
    TEST_ASSERT_TRUE(withoutOtaSlot["chipCores"].isNull());
    TEST_ASSERT_EQUAL_UINT32(0, withoutOtaSlot["chipRevision"]);
    TEST_ASSERT_EQUAL_UINT32(0, withoutOtaSlot["psramSizeBytes"]);
}

void test_parses_canonical_decision_and_orders_artifacts() {
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_TRUE(
        firmware::parseDecision(VALID_RESPONSE, "ossm", decision, error));
    TEST_ASSERT_TRUE(decision.shouldUpdate);
    TEST_ASSERT_EQUAL_INT(1, decision.protocolVersion);
    TEST_ASSERT_EQUAL_STRING("update-available", decision.reason.c_str());
    TEST_ASSERT_EQUAL_STRING("staging", decision.assignedTrack.c_str());
    TEST_ASSERT_EQUAL_STRING("official", decision.firmwareOrigin.c_str());
    TEST_ASSERT_EQUAL_STRING("current.jws.token",
                             decision.currentProvenance.c_str());
    TEST_ASSERT_EQUAL_STRING("target.jws.token",
                             decision.provenance.c_str());
    TEST_ASSERT_TRUE(decision.trackChanged);
    TEST_ASSERT_EQUAL_STRING("1.0.35", decision.nextHopVersion.c_str());
    TEST_ASSERT_EQUAL_STRING(
        "0123456789abcdef0123456789abcdef01234567",
        decision.buildSha.c_str());
    TEST_ASSERT_EQUAL_UINT32(1, decision.artifactCount);
    TEST_ASSERT_EQUAL_STRING("application", decision.artifacts[0].role.c_str());
}

void test_accepts_legacy_update_available_alias() {
    const std::string payload = mutateResponse([](JsonDocument &document) {
        document.remove("protocolVersion");
        document.remove("shouldUpdate");
        document.remove("reason");
        document["update"].as<JsonObject>().remove("buildSha");
    });
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_TRUE(
        firmware::parseDecision(payload, "ossm", decision, error));
    TEST_ASSERT_TRUE(decision.shouldUpdate);
    TEST_ASSERT_TRUE(decision.buildSha.empty());
}

void test_rejects_conflicting_decision_booleans_and_protocols() {
    firmware::Decision decision;
    std::string error;
    std::string payload = mutateResponse(
        [](JsonDocument &document) { document["updateAvailable"] = false; });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));

    payload = mutateResponse(
        [](JsonDocument &document) { document["protocolVersion"] = 2; });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));
}

void test_validates_canonical_reason_decision_pairing() {
    firmware::Decision decision;
    std::string error;
    std::string payload = mutateResponse([](JsonDocument &document) {
        document["reason"] = "already-current";
    });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));

    payload = mutateResponse([](JsonDocument &document) {
        document["reason"] = "unexpected-reason";
    });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));

    payload = mutateResponse([](JsonDocument &document) {
        document["shouldUpdate"] = false;
        document["updateAvailable"] = false;
        document["reason"] = "incompatible-device";
        document["targetVersion"] = nullptr;
        document["nextHopVersion"] = nullptr;
        document["update"] = nullptr;
    });
    TEST_ASSERT_TRUE(
        firmware::parseDecision(payload, "ossm", decision, error));
    TEST_ASSERT_FALSE(decision.shouldUpdate);
    TEST_ASSERT_EQUAL_STRING("incompatible-device", decision.reason.c_str());
}

void test_rejects_running_build_with_case_or_abbreviated_sha() {
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_TRUE(
        firmware::parseDecision(VALID_RESPONSE, "ossm", decision, error));

    firmware::DeviceReport report = matchingReport();
    report.currentBuild = "0123456789ABCDEF";
    // Cross-track rebuilds are intentional because the assigned track is
    // compiled into the firmware, even when source SHA and version match.
    TEST_ASSERT_TRUE(
        firmware::validateDecisionForReport(report, decision, error));

    decision.assignedTrack = report.reportedTrack;
    decision.trackChanged = false;
    TEST_ASSERT_FALSE(
        firmware::validateDecisionForReport(report, decision, error));

    report.currentBuild = "fedcba9876543210";
    TEST_ASSERT_TRUE(
        firmware::validateDecisionForReport(report, decision, error));

    decision.nextHopVersion = report.currentVersion;
    TEST_ASSERT_TRUE(
        firmware::validateDecisionForReport(report, decision, error));

    decision.buildSha.clear();
    TEST_ASSERT_FALSE(
        firmware::validateDecisionForReport(report, decision, error));

    decision.assignedTrack = "staging";
    decision.trackChanged = true;
    TEST_ASSERT_TRUE(
        firmware::validateDecisionForReport(report, decision, error));
}

void test_rejects_mismatched_report_identity() {
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_TRUE(
        firmware::parseDecision(VALID_RESPONSE, "ossm", decision, error));
    firmware::DeviceReport report = matchingReport();
    report.currentVersion = "1.0.33";
    TEST_ASSERT_FALSE(
        firmware::validateDecisionForReport(report, decision, error));
}

const std::string STAGING_STORAGE = "https://meuaxbjzqrszxdvmacug.supabase.co";
const std::string PRODUCTION_STORAGE =
    "https://acjajruwevyyatztbkdf.supabase.co";
const std::string RELEASES = "/storage/v1/object/public/ossm-firmware/releases/";

// Whether an answer whose file has this address is accepted. A refused one has
// to name the address as the reason: the OSSM then says that the update is
// refused, not that it could not reach the server.
bool acceptsAddress(const std::string &url) {
    const std::string payload = mutateResponse([&](JsonDocument &document) {
        document["update"]["artifacts"][0]["url"] = url;
    });
    firmware::Decision decision;
    std::string error;
    if (firmware::parseDecision(payload, "ossm", decision, error)) return true;
    TEST_ASSERT_EQUAL_STRING_MESSAGE(firmware::FOREIGN_ARTIFACT_ADDRESS,
                                     error.c_str(), url.c_str());
    TEST_ASSERT_EQUAL_MESSAGE(0, decision.artifactCount, url.c_str());
    return false;
}

void test_accepts_only_our_two_release_storages() {
    const std::string file = RELEASES + "1.0.35/0123456789abcdef/v2/firmware.bin";
    TEST_ASSERT_TRUE(acceptsAddress(STAGING_STORAGE + file));
    TEST_ASSERT_TRUE(acceptsAddress(PRODUCTION_STORAGE + file));

    for (const std::string host : {
             "https://example.supabase.co",
             "https://evil.example",
             "https://supabase.co",
             "https://acjajruwevyyatztbkdf.supabase.co.evil.example",
             "https://xacjajruwevyyatztbkdf.supabase.co",
             "https://acjajruwevyyatztbkdf.supabase.co:8443",
             "https://acjajruwevyyatztbkdf.supabase.co.",
             "https://user@acjajruwevyyatztbkdf.supabase.co",
             "https://evil.example@acjajruwevyyatztbkdf.supabase.co",
             "https://ACJAJRUWEVYYATZTBKDF.supabase.co",
             "https://",
             "http://acjajruwevyyatztbkdf.supabase.co",
             "HTTPS://acjajruwevyyatztbkdf.supabase.co",
             "",
         }) {
        TEST_ASSERT_FALSE_MESSAGE(acceptsAddress(host + file), host.c_str());
    }
}

void test_accepts_only_plain_paths_in_the_release_folder() {
    for (const std::string path : {
             "/storage/v1/object/public/lkbx-firmware/releases/1.0.35/firmware.bin",
             "/storage/v1/object/public/ossm-firmware/1.0.35/firmware.bin",
             "/storage/v1/object/sign/ossm-firmware/releases/1.0.35/firmware.bin",
             "/releases/firmware.bin",
         }) {
        TEST_ASSERT_FALSE_MESSAGE(acceptsAddress(STAGING_STORAGE + path),
                                  path.c_str());
    }
    for (const std::string object : {
             "", "/", "..", ".", "../firmware.bin", "1.0.35/../firmware.bin",
             "1.0.35/./firmware.bin", "1.0.35//firmware.bin",
             "1.0.35/firmware.bin/", "1.0.35/..", "%2e%2e/firmware.bin",
             "1.0.35/%2E./firmware.bin", "1.0.35\\..\\firmware.bin",
             "1.0.35/firmware.bin?download=1", "1.0.35/firmware.bin#x",
             "1.0.35/firm ware.bin", "1.0.35/firmware.bin\r\nX: y",
             "1.0.35;x/firmware.bin", "1.0.35/f\xC3\xBCr.bin",
         }) {
        TEST_ASSERT_FALSE_MESSAGE(
            acceptsAddress(STAGING_STORAGE + RELEASES + object), object.c_str());
    }
    // Dots inside a name are part of the name.
    TEST_ASSERT_TRUE(
        acceptsAddress(STAGING_STORAGE + RELEASES + "1.0.35-rc..1/a_b-c.bin"));
}

void test_rejects_bad_hash_build_sha_and_missing_fields() {
    std::string payload = VALID_RESPONSE;
    const auto hash = payload.find(std::string(64, 'a'));
    payload.replace(hash, 64, "bad");
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));

    payload = mutateResponse([](JsonDocument &document) {
        document["update"]["buildSha"] = "not-a-git-sha";
    });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));

    payload = mutateResponse([](JsonDocument &document) {
        document["update"].as<JsonObject>().remove("buildSha");
    });
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));
    TEST_ASSERT_FALSE(firmware::parseDecision("{}", "ossm", decision, error));
}

void test_semver_accepts_release_pre_release_and_build_versions() {
    TEST_ASSERT_TRUE(firmware::isSemver("1.0.77"));
    TEST_ASSERT_TRUE(firmware::isSemver("1.0.77-rc.1"));
    TEST_ASSERT_TRUE(firmware::isSemver("1.0.77+build.5"));
    TEST_ASSERT_TRUE(firmware::isSemver("1.0.77-rc.1+build.5"));
    TEST_ASSERT_TRUE(firmware::isSemver("1.0.77-beta-2"));
    TEST_ASSERT_TRUE(firmware::isSemver("10.20.30"));
    // Exactly 32 characters.
    const std::string longest = "1.0.0-" + std::string(26, 'a');
    TEST_ASSERT_EQUAL(32, longest.size());
    TEST_ASSERT_TRUE(firmware::isSemver(longest));
}

void test_semver_rejects_long_or_malformed_suffixes() {
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-" + std::string(100, 'a')));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0+"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-a b"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-rc_1"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-rc\n"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0-\xC3\xA9"));
    TEST_ASSERT_FALSE(firmware::isSemver(std::string("1.0.0-a\0b", 9)));
    // 33 characters, with and without a suffix.
    const std::string withSuffix = "1.0.0-" + std::string(27, 'a');
    TEST_ASSERT_EQUAL(33, withSuffix.size());
    TEST_ASSERT_FALSE(firmware::isSemver(withSuffix));
    const std::string numeric = "123456789012345.1234567890.123456";
    TEST_ASSERT_EQUAL(33, numeric.size());
    TEST_ASSERT_FALSE(firmware::isSemver(numeric));
    // The core is still checked as before.
    TEST_ASSERT_FALSE(firmware::isSemver(""));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0-rc.1"));
    TEST_ASSERT_FALSE(firmware::isSemver("1..0"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.0.0"));
    TEST_ASSERT_FALSE(firmware::isSemver("v1.0.0"));
    TEST_ASSERT_FALSE(firmware::isSemver("1.0.-rc"));
}

void test_rejects_decision_with_long_target_version() {
    const std::string payload = mutateResponse([](JsonDocument &document) {
        document["targetVersion"] = "1.0.35-" + std::string(100, 'a');
    });
    firmware::Decision decision;
    std::string error;
    TEST_ASSERT_FALSE(
        firmware::parseDecision(payload, "ossm", decision, error));
    TEST_ASSERT_TRUE(decision.targetVersion.empty());
}

// --- What a signature has to cover -------------------------------------------

struct SignedOffer {
    firmware::DeviceReport running = matchingReport();
    firmware::Decision decision;
    std::string board = "v2";
    firmware::SignedRelease release;

    SignedOffer() {
        std::string error;
        TEST_ASSERT_TRUE(
            firmware::parseDecision(VALID_RESPONSE, "ossm", decision, error));
        release.track = "staging";
        release.deviceType = "ossm";
        release.hardwareVariant = "v2";
        release.kind = "firmware";
        release.version = "1.0.35";
        release.buildSha = decision.buildSha;
        release.applicationSha256 = std::string(64, 'a');
        release.applicationSizeBytes = 1024;
    }

    firmware::UpdateRefusal check() const {
        return firmware::checkSignedOffer(running, decision, board, release);
    }
};

void assertRefusal(const firmware::UpdateRefusal expected,
                   const std::function<void(SignedOffer &)> &change,
                   const char *what) {
    SignedOffer offer;
    change(offer);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(firmware::updateRefusalCode(expected),
                                     firmware::updateRefusalCode(offer.check()),
                                     what);
}

void test_a_signature_covers_exactly_one_release() {
    using firmware::UpdateRefusal;
    assertRefusal(UpdateRefusal::NONE, [](SignedOffer &) {}, "the release");
    // A move to the other track, as the lab's OSSMs make it, and an older
    // release are releases like any other.
    TEST_ASSERT_EQUAL_STRING("main", SignedOffer().running.reportedTrack.c_str());
    assertRefusal(UpdateRefusal::NONE, [](SignedOffer &o) {
        o.running.currentVersion = "1.0.99";
    }, "an older release");
    assertRefusal(UpdateRefusal::NONE, [](SignedOffer &o) {
        o.release.buildSha = "0123456";
    }, "a short build name");

    const auto mismatch = UpdateRefusal::RELEASE_MISMATCH;
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.track = "main"; }, "track");
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.deviceType = "radr"; }, "device");
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.kind = "migration"; }, "kind");
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.version = "1.0.34"; }, "version");
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.buildSha = "fedcba9"; }, "build");
    assertRefusal(mismatch, [](SignedOffer &o) { o.release.buildSha.clear(); }, "no build");
    assertRefusal(mismatch, [](SignedOffer &o) {
        o.release.applicationSha256 = std::string(64, 'b');
    }, "checksum");
    assertRefusal(mismatch, [](SignedOffer &o) {
        o.release.applicationSha256.clear();
        o.decision.artifacts[0].sha256.clear();
    }, "no checksum");
    assertRefusal(mismatch, [](SignedOffer &o) { ++o.release.applicationSizeBytes; }, "size");
    assertRefusal(mismatch, [](SignedOffer &o) { o.decision.artifactCount = 0; }, "no file");
    assertRefusal(mismatch, [](SignedOffer &o) {
        o.decision.artifacts[0].role = "filesystem";
    }, "no application");
    assertRefusal(mismatch, [](SignedOffer &o) {
        o.decision.artifacts[1] = o.decision.artifacts[0];
        o.decision.artifactCount = 2;
    }, "two applications");

    assertRefusal(UpdateRefusal::UNSIGNED_ARTIFACT, [](SignedOffer &o) {
        o.decision.artifacts[1] = o.decision.artifacts[0];
        o.decision.artifacts[1].role = "filesystem";
        o.decision.artifactCount = 2;
    }, "a second file");
}

void test_a_release_for_the_other_board_is_refused() {
    using firmware::UpdateRefusal;
    const auto wrong = UpdateRefusal::WRONG_HARDWARE;
    assertRefusal(wrong, [](SignedOffer &o) { o.board = "v1"; }, "V2 on V1");
    assertRefusal(wrong, [](SignedOffer &o) { o.release.hardwareVariant = "v1"; }, "V1 on V2");
    assertRefusal(wrong, [](SignedOffer &o) { o.release.hardwareVariant = "default"; }, "no board");
    assertRefusal(wrong, [](SignedOffer &o) { o.release.hardwareVariant.clear(); }, "nothing");
    assertRefusal(wrong, [](SignedOffer &o) {
        o.board.clear();
        o.release.hardwareVariant.clear();
    }, "unknown board");
}

void test_the_board_goes_by_the_flash_chip() {
    TEST_ASSERT_EQUAL_STRING("v1", firmware::hardwareVariantFor(4194304));
    TEST_ASSERT_EQUAL_STRING("v2", firmware::hardwareVariantFor(16777216));
    TEST_ASSERT_EQUAL_STRING("v1", firmware::hardwareVariantFor(8388608));
    TEST_ASSERT_EQUAL_STRING("v1", firmware::hardwareVariantFor(0));
}

void test_every_refusal_has_its_own_code_and_words() {
    using firmware::UpdateRefusal;
    std::string codes, words;
    for (const auto refusal :
         {UpdateRefusal::MISSING_PROVENANCE, UpdateRefusal::INVALID_PROVENANCE,
          UpdateRefusal::RELEASE_MISMATCH, UpdateRefusal::UNSIGNED_ARTIFACT,
          UpdateRefusal::WRONG_HARDWARE, UpdateRefusal::FOREIGN_ADDRESS}) {
        const std::string code = firmware::updateRefusalCode(refusal);
        const std::string text = firmware::describeUpdateRefusal(refusal);
        TEST_ASSERT_TRUE(code.size() >= 8 && code.size() <= 32);
        TEST_ASSERT_EQUAL(std::string::npos, codes.find(code));
        TEST_ASSERT_EQUAL(std::string::npos, words.find(text));
        codes += code + "|";
        words += text + "|";
    }
    TEST_ASSERT_EQUAL_STRING("", firmware::updateRefusalCode(UpdateRefusal::NONE));
}

void test_the_dashboard_learns_what_was_refused() {
    firmware::RefusedUpdate refused;
    const auto report = [&]() {
        JsonDocument document;
        document["version"] = "1.0.34";
        refused.addTo(document);
        std::string text;
        serializeJson(document, text);
        return text;
    };
    // An ordinary report stays as it is.
    TEST_ASSERT_EQUAL_STRING(R"({"version":"1.0.34"})", report().c_str());

    refused.keep(firmware::UpdateRefusal::WRONG_HARDWARE, SignedOffer().decision);
    TEST_ASSERT_EQUAL_STRING(
        R"({"version":"1.0.34","updateRefused":{"reason":"wrong-hardware",)"
        R"("track":"staging","version":"1.0.35",)"
        R"("buildSha":"0123456789abcdef0123456789abcdef01234567"}})",
        report().c_str());

    // The answer was refused before it was read to the end.
    refused.keep(firmware::UpdateRefusal::FOREIGN_ADDRESS, {});
    TEST_ASSERT_EQUAL_STRING(
        R"({"version":"1.0.34","updateRefused":{"reason":"foreign-address"}})",
        report().c_str());

    refused.forget();
    TEST_ASSERT_EQUAL_STRING(R"({"version":"1.0.34"})", report().c_str());
}

void test_a_token_has_one_spelling() {
    std::vector<unsigned char> bytes;
    const auto decodes = [&](const char *text) {
        return firmware::provenance::decodeBase64Url(text, bytes);
    };
    TEST_ASSERT_TRUE(decodes("YWJj"));
    TEST_ASSERT_EQUAL(3, bytes.size());
    TEST_ASSERT_EQUAL_MEMORY("abc", bytes.data(), 3);
    TEST_ASSERT_TRUE(decodes("YWI"));
    TEST_ASSERT_EQUAL(2, bytes.size());
    TEST_ASSERT_TRUE(decodes("-_8"));
    for (const char *text : {"", "Y", "YWJjY", "YWI=", "YW==", "+_8", "-/8",
                             "YWJ", "YWJj\n", "YW Jj", "YWJj."}) {
        TEST_ASSERT_FALSE_MESSAGE(decodes(text), text);
        TEST_ASSERT_TRUE_MESSAGE(bytes.empty(), text);
    }
}

}  // namespace

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_serializes_version_identity_and_hardware_fields);
    RUN_TEST(test_parses_canonical_decision_and_orders_artifacts);
    RUN_TEST(test_accepts_legacy_update_available_alias);
    RUN_TEST(test_rejects_conflicting_decision_booleans_and_protocols);
    RUN_TEST(test_validates_canonical_reason_decision_pairing);
    RUN_TEST(test_rejects_running_build_with_case_or_abbreviated_sha);
    RUN_TEST(test_rejects_mismatched_report_identity);
    RUN_TEST(test_accepts_only_our_two_release_storages);
    RUN_TEST(test_accepts_only_plain_paths_in_the_release_folder);
    RUN_TEST(test_rejects_bad_hash_build_sha_and_missing_fields);
    RUN_TEST(test_semver_accepts_release_pre_release_and_build_versions);
    RUN_TEST(test_semver_rejects_long_or_malformed_suffixes);
    RUN_TEST(test_rejects_decision_with_long_target_version);
    RUN_TEST(test_a_signature_covers_exactly_one_release);
    RUN_TEST(test_a_release_for_the_other_board_is_refused);
    RUN_TEST(test_the_board_goes_by_the_flash_chip);
    RUN_TEST(test_every_refusal_has_its_own_code_and_words);
    RUN_TEST(test_the_dashboard_learns_what_was_refused);
    RUN_TEST(test_a_token_has_one_spelling);
    return UNITY_END();
}
