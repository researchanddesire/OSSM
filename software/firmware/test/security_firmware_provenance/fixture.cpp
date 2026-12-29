// Runs the OSSM's own check of an offered update on the host.
//
// FirmwareProvenance.h and FirmwareUpdateProtocol.h are compiled unchanged,
// except that test_response.py swaps the staging release key for a key it
// makes for one run. ES256 and SHA-256 are OpenSSL (mocks/mbedtls); NVS is a
// map that shows what was stored.
//
//   fixture <cases.json>  checks each offered update with
//                         provenance::stageUpdate and prints one JSON line
//                         per case

#include <ArduinoJson.h>

#include <fstream>
#include <iostream>
#include <iterator>
#include <string>

#include "FirmwareProvenance.h"

int main(int argc, char **argv) {
    if (argc != 2) {
        std::cerr << "usage: fixture <cases.json>\n";
        return 2;
    }
    std::ifstream file(argv[1]);
    const std::string text((std::istreambuf_iterator<char>(file)),
                           std::istreambuf_iterator<char>());
    JsonDocument cases;
    if (deserializeJson(cases, text)) {
        std::cerr << "unreadable cases file\n";
        return 2;
    }
    for (JsonObjectConst item : cases.as<JsonArrayConst>()) {
        firmware::Decision decision;
        decision.shouldUpdate = item["shouldUpdate"] | true;
        decision.reportedTrack = item["reportedTrack"] | "staging";
        decision.assignedTrack = item["assignedTrack"] | "staging";
        decision.currentVersion = item["currentVersion"] | "1.0.34";
        decision.nextHopVersion = item["nextHopVersion"] | "";
        decision.targetVersion = decision.nextHopVersion;
        decision.buildSha = item["buildSha"] | "";
        decision.kind = item["kind"] | "firmware";
        decision.provenance = item["token"] | "";
        for (JsonObjectConst artifact : item["artifacts"].as<JsonArrayConst>()) {
            firmware::Artifact &offered =
                decision.artifacts[decision.artifactCount++];
            offered.role = artifact["role"] | "";
            offered.url = artifact["url"] | "";
            offered.sha256 = artifact["sha256"] | "";
            offered.sizeBytes = artifact["sizeBytes"] | std::uint32_t{0};
            offered.installOrder = artifact["installOrder"] | 0;
        }
        firmware::DeviceReport running;
        running.deviceType = item["deviceType"] | "ossm";
        running.reportedTrack = decision.reportedTrack;
        running.currentVersion = decision.currentVersion;
        running.currentBuild = item["currentBuild"] | "fedcba9876543210";
        running.firmwareHash = std::string(64, '9');

        fixturePreferences.clear();
        std::string signedSha256 = "left over from an earlier check";
        const auto refusal = firmware::provenance::stageUpdate(
            running, decision, item["board"] | "v2", signedSha256);

        JsonDocument result;
        result["name"] = item["name"];
        result["refusal"] = firmware::updateRefusalCode(refusal);
        const auto pending = fixturePreferences.find("pending");
        result["pending"] = pending != fixturePreferences.end() &&
                            pending->second == decision.provenance;
        result["stored"] = fixturePreferences.size();
        result["signedSha256"] = signedSha256;
        serializeJson(result, std::cout);
        std::cout << '\n';
    }
    return 0;
}
