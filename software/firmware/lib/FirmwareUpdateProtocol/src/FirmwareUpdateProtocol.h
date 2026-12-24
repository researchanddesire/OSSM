#pragma once

#include <ArduinoJson.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <string>

namespace firmware {

constexpr int PROTOCOL_VERSION = 1;
constexpr std::size_t MAX_ARTIFACTS = 8;

struct DeviceReport {
    int protocolVersion = PROTOCOL_VERSION;
    std::string deviceType;
    std::string deviceId;
    std::string reportedTrack;
    std::string currentVersion;
    std::string currentBuild;
    std::string firmwareHash;
    int provenanceCapability = 1;
    std::string firmwareProvenance;
    std::string chip;
    std::uint32_t chipRevision = 0;
    std::uint32_t chipCores = 0;
    std::string hardwareRevision;
    std::uint32_t flashSizeBytes = 0;
    std::uint32_t psramSizeBytes = 0;
    std::uint32_t otaSlotSizeBytes = 0;
    std::string partitionLayout;
};

struct Artifact {
    std::string role;
    std::string url;
    std::string sha256;
    std::uint32_t sizeBytes = 0;
    int installOrder = 0;
};

struct Decision {
    int protocolVersion = PROTOCOL_VERSION;
    bool shouldUpdate = false;
    std::string reason;
    std::string reportedTrack;
    std::string assignedTrack;
    bool trackChanged = false;
    std::string currentVersion;
    std::string targetVersion;
    std::string nextHopVersion;
    std::string releaseId;
    std::string buildSha;
    std::string firmwareOrigin;
    std::string currentProvenance;
    std::string provenance;
    std::string kind;
    std::array<Artifact, MAX_ARTIFACTS> artifacts{};
    std::size_t artifactCount = 0;
    std::uint32_t nextCheckSeconds = 0;
};

inline bool isTrack(const std::string &value) {
    return value == "main" || value == "staging";
}

// The longest version accepted. A version is shown on the update page and
// forwarded in the Bluetooth state, so it is kept short.
constexpr std::size_t MAX_VERSION_LENGTH = 32;

inline bool isSemverSuffixCharacter(const char character) {
    return (character >= '0' && character <= '9') ||
           (character >= 'A' && character <= 'Z') ||
           (character >= 'a' && character <= 'z') || character == '.' ||
           character == '-' || character == '+';
}

// MAJOR.MINOR.PATCH, optionally followed by '-' or '+' and a non-empty
// pre-release or build suffix of [0-9A-Za-z.+-].
inline bool isSemver(const std::string &value) {
    if (value.size() > MAX_VERSION_LENGTH) return false;
    int dots = 0;
    bool digitInPart = false;
    std::size_t index = 0;
    for (; index < value.size(); ++index) {
        const char character = value[index];
        if (character == '.') {
            if (!digitInPart || ++dots > 2) return false;
            digitInPart = false;
        } else if (character == '+' || character == '-') {
            break;
        } else if (std::isdigit(static_cast<unsigned char>(character))) {
            digitInPart = true;
        } else {
            return false;
        }
    }
    if (dots != 2 || !digitInPart) return false;
    if (index == value.size()) return true;
    const std::size_t suffix = index + 1;
    return suffix < value.size() &&
           std::all_of(value.begin() + suffix, value.end(),
                       isSemverSuffixCharacter);
}

inline bool isSha256(const std::string &value) {
    return value.size() == 64 &&
           std::all_of(value.begin(), value.end(), [](const char character) {
               return std::isxdigit(static_cast<unsigned char>(character));
           });
}

inline bool isBuildSha(const std::string &value) {
    return value.size() >= 7 && value.size() <= 64 &&
           std::all_of(value.begin(), value.end(), [](const char character) {
               return std::isxdigit(static_cast<unsigned char>(character));
           });
}

inline bool isDecisionReason(const std::string &value) {
    return value == "update-available" || value == "already-current" ||
           value == "no-target" || value == "updates-disabled" ||
           value == "release-paused" || value == "rollout-denied" ||
           value == "incompatible-device";
}

// Repository build IDs may be reported as either full or abbreviated Git SHAs.
// Treat either prefix as the same build and compare without case sensitivity.
inline bool isSameBuild(const std::string &left, const std::string &right) {
    if (!isBuildSha(left) || !isBuildSha(right)) return false;
    const std::size_t length = std::min(left.size(), right.size());
    for (std::size_t index = 0; index < length; ++index) {
        if (std::tolower(static_cast<unsigned char>(left[index])) !=
            std::tolower(static_cast<unsigned char>(right[index]))) {
            return false;
        }
    }
    return true;
}

inline bool isArtifactRole(const std::string &role) {
    return role == "application" || role == "filesystem" ||
           role == "bootloader" || role == "partitions" ||
           role == "manifest";
}

// The Supabase Storage hosts the dashboard serves firmware from: production
// (main releases) and staging (staging releases). Both are trusted on every
// build, because the dashboard can move an OSSM to the other track and then
// offers that track's releases. Any other host, including any other
// *.supabase.co project, is refused. The Lockbox and the RADR hold the same
// list.
inline constexpr const char *TRUSTED_ARTIFACT_HOSTS[] = {
    "acjajruwevyyatztbkdf.supabase.co",
    "meuaxbjzqrszxdvmacug.supabase.co",
};

inline bool isTrustedArtifactHost(const std::string &host) {
    for (const char *trusted : TRUSTED_ARTIFACT_HOSTS) {
        if (host == trusted) return true;
    }
    return false;
}

// The object name after the bucket's releases/ prefix: path segments of
// letters, digits, '.', '_' and '-' only, none of them empty, "." or "..".
// So an address that passes the prefix test can never name an object outside
// the release folder, however a server or proxy reads it.
inline bool isPlainReleaseObjectPath(const std::string &path) {
    std::size_t start = 0;
    while (start <= path.size()) {
        const std::size_t end = std::min(path.find('/', start), path.size());
        const std::string segment = path.substr(start, end - start);
        if (segment.empty() || segment == "." || segment == "..") return false;
        for (const char character : segment) {
            if (!std::isalnum(static_cast<unsigned char>(character)) &&
                character != '.' && character != '_' && character != '-') {
                return false;
            }
        }
        start = end + 1;
    }
    return true;
}

inline bool isHttpsArtifactUrl(const std::string &url,
                               const std::string &expectedBucket) {
    const std::string prefix = "https://";
    const std::string storagePath =
        "/storage/v1/object/public/" + expectedBucket + "/releases/";
    if (url.rfind(prefix, 0) != 0) return false;
    const auto hostEnd = url.find('/', prefix.size());
    if (hostEnd == std::string::npos) return false;
    // A port, a user name or anything else beside the name is part of the
    // compared text, so it is refused here as well.
    if (!isTrustedArtifactHost(
            url.substr(prefix.size(), hostEnd - prefix.size()))) {
        return false;
    }
    if (url.compare(hostEnd, storagePath.size(), storagePath) != 0) return false;
    return isPlainReleaseObjectPath(url.substr(hostEnd + storagePath.size()));
}

// parseDecision's error for a file that is not in our release storage. The
// caller tells it from an answer it could not read, because this one is a
// refused update and not a server that failed.
inline constexpr const char *FOREIGN_ARTIFACT_ADDRESS =
    "the update is not in Research + Desire's release storage";

inline std::string serializeReport(const DeviceReport &report) {
    JsonDocument document;
    document["protocolVersion"] = report.protocolVersion;
    document["deviceType"] = report.deviceType;
    document["deviceId"] = report.deviceId;
    document["reportedTrack"] = report.reportedTrack;
    document["currentVersion"] = report.currentVersion;
    if (!report.currentBuild.empty())
        document["currentBuild"] = report.currentBuild;
    if (!report.firmwareHash.empty())
        document["firmwareHash"] = report.firmwareHash;
    document["provenanceCapability"] = report.provenanceCapability;
    if (!report.firmwareProvenance.empty())
        document["firmwareProvenance"] = report.firmwareProvenance;
    if (!report.chip.empty()) document["chip"] = report.chip;
    document["chipRevision"] = report.chipRevision;
    if (report.chipCores > 0) document["chipCores"] = report.chipCores;
    if (!report.hardwareRevision.empty())
        document["hardwareRevision"] = report.hardwareRevision;
    if (report.flashSizeBytes > 0)
        document["flashSizeBytes"] = report.flashSizeBytes;
    document["psramSizeBytes"] = report.psramSizeBytes;
    if (report.otaSlotSizeBytes > 0)
        document["otaSlotSizeBytes"] = report.otaSlotSizeBytes;
    if (!report.partitionLayout.empty())
        document["partitionLayout"] = report.partitionLayout;
    std::string output;
    serializeJson(document, output);
    return output;
}

inline bool readRequiredString(JsonVariantConst value, std::string &output) {
    if (!value.is<const char *>()) return false;
    output = value.as<const char *>();
    return !output.empty();
}

inline bool readNullableVersion(JsonVariantConst value, std::string &output) {
    if (value.isNull()) {
        output.clear();
        return true;
    }
    return readRequiredString(value, output) && isSemver(output);
}

inline bool parseDecision(const std::string &payload,
                          const std::string &expectedDeviceType,
                          Decision &decision, std::string &error) {
    JsonDocument document;
    const auto jsonError = deserializeJson(document, payload);
    if (jsonError) {
        error = "invalid JSON";
        return false;
    }

    Decision parsed;
    const JsonVariantConst protocolVersion = document["protocolVersion"];
    if (!protocolVersion.isNull()) {
        if (!protocolVersion.is<int>() ||
            protocolVersion.as<int>() != PROTOCOL_VERSION) {
            error = "unsupported protocol version";
            return false;
        }
        parsed.protocolVersion = protocolVersion.as<int>();
    }

    const bool hasShouldUpdate = document["shouldUpdate"].is<bool>();
    const bool hasUpdateAvailable = document["updateAvailable"].is<bool>();
    if ((!hasShouldUpdate && !hasUpdateAvailable) ||
        (hasShouldUpdate && hasUpdateAvailable &&
         document["shouldUpdate"].as<bool>() !=
             document["updateAvailable"].as<bool>())) {
        error = "missing or conflicting update decision";
        return false;
    }
    parsed.shouldUpdate = hasShouldUpdate
                              ? document["shouldUpdate"].as<bool>()
                              : document["updateAvailable"].as<bool>();

    const JsonVariantConst reason = document["reason"];
    const bool canonicalResponse = !protocolVersion.isNull() ||
                                   hasShouldUpdate || !reason.isNull();
    if (canonicalResponse) {
        if (!hasShouldUpdate || !readRequiredString(reason, parsed.reason) ||
            !isDecisionReason(parsed.reason) ||
            parsed.shouldUpdate != (parsed.reason == "update-available")) {
            error = "invalid canonical update reason";
            return false;
        }
    }

    if (!document["trackChanged"].is<bool>() ||
        !document["nextCheckSeconds"].is<std::uint32_t>() ||
        !readRequiredString(document["reportedTrack"], parsed.reportedTrack) ||
        !readRequiredString(document["assignedTrack"], parsed.assignedTrack) ||
        !readRequiredString(document["currentVersion"], parsed.currentVersion) ||
        !readNullableVersion(document["targetVersion"], parsed.targetVersion) ||
        !readNullableVersion(document["nextHopVersion"], parsed.nextHopVersion) ||
        !isTrack(parsed.reportedTrack) || !isTrack(parsed.assignedTrack) ||
        !isSemver(parsed.currentVersion)) {
        error = "missing or invalid response fields";
        return false;
    }

    parsed.trackChanged = document["trackChanged"].as<bool>();
    parsed.nextCheckSeconds = document["nextCheckSeconds"].as<std::uint32_t>();
    if (!document["firmwareOrigin"].isNull() &&
        !readRequiredString(document["firmwareOrigin"], parsed.firmwareOrigin)) {
        error = "invalid firmware origin";
        return false;
    }
    if (!document["currentProvenance"].isNull() &&
        !readRequiredString(document["currentProvenance"], parsed.currentProvenance)) {
        error = "invalid current firmware provenance";
        return false;
    }
    if (!parsed.shouldUpdate) {
        if (!document["update"].isNull()) {
            error = "no-update response contains update data";
            return false;
        }
        decision = parsed;
        return true;
    }

    JsonObjectConst update = document["update"].as<JsonObjectConst>();
    JsonArrayConst artifacts = update["artifacts"].as<JsonArrayConst>();
    if (update.isNull() || artifacts.isNull() || artifacts.size() == 0 ||
        artifacts.size() > MAX_ARTIFACTS ||
        !readRequiredString(update["releaseId"], parsed.releaseId) ||
        !readRequiredString(update["kind"], parsed.kind) ||
        (parsed.kind != "firmware" && parsed.kind != "migration") ||
        parsed.nextHopVersion.empty()) {
        error = "invalid update metadata";
        return false;
    }

    if (!update["buildSha"].isNull()) {
        if (!readRequiredString(update["buildSha"], parsed.buildSha) ||
            !isBuildSha(parsed.buildSha)) {
            error = "invalid update build SHA";
            return false;
        }
    } else if (canonicalResponse) {
        error = "canonical update response is missing build SHA";
        return false;
    }
    if (!update["provenance"].isNull() &&
        !readRequiredString(update["provenance"], parsed.provenance)) {
        error = "invalid update firmware provenance";
        return false;
    }

    const std::string expectedBucket = expectedDeviceType + "-firmware";
    std::array<bool, MAX_ARTIFACTS> seenOrders{};
    for (JsonObjectConst item : artifacts) {
        Artifact artifact;
        if (!readRequiredString(item["role"], artifact.role) ||
            !readRequiredString(item["url"], artifact.url) ||
            !readRequiredString(item["sha256"], artifact.sha256) ||
            !item["sizeBytes"].is<std::uint32_t>() ||
            !item["installOrder"].is<int>() ||
            !isArtifactRole(artifact.role) || !isSha256(artifact.sha256)) {
            error = "invalid artifact";
            return false;
        }
        if (!isHttpsArtifactUrl(artifact.url, expectedBucket)) {
            error = FOREIGN_ARTIFACT_ADDRESS;
            return false;
        }
        artifact.sizeBytes = item["sizeBytes"].as<std::uint32_t>();
        artifact.installOrder = item["installOrder"].as<int>();
        if (artifact.sizeBytes == 0 || artifact.installOrder < 0 ||
            artifact.installOrder >= static_cast<int>(MAX_ARTIFACTS) ||
            seenOrders[artifact.installOrder]) {
            error = "invalid artifact size or order";
            return false;
        }
        seenOrders[artifact.installOrder] = true;
        parsed.artifacts[parsed.artifactCount++] = artifact;
    }

    std::sort(parsed.artifacts.begin(),
              parsed.artifacts.begin() + parsed.artifactCount,
              [](const Artifact &left, const Artifact &right) {
                  return left.installOrder < right.installOrder;
              });
    decision = parsed;
    return true;
}

inline bool validateDecisionForReport(const DeviceReport &report,
                                      const Decision &decision,
                                      std::string &error) {
    if (decision.reportedTrack != report.reportedTrack ||
        decision.currentVersion != report.currentVersion ||
        decision.trackChanged !=
            (decision.reportedTrack != decision.assignedTrack)) {
        error = "firmware response does not match device report";
        return false;
    }
    if (decision.shouldUpdate &&
        decision.assignedTrack == report.reportedTrack) {
        if (isSameBuild(report.currentBuild, decision.buildSha)) {
            error = "firmware response selected the running build";
            return false;
        }
        // Legacy responses do not identify the build. On the same track, a
        // same-version offer cannot be distinguished from the running image.
        if (decision.buildSha.empty() &&
            decision.nextHopVersion == report.currentVersion) {
            error = "firmware response selected the running version";
            return false;
        }
    }
    return true;
}

// The board a release has to be built for: V2 has 16 MB of flash and V1 has
// 4 MB. The dashboard chooses the release by the same reported size
// (VERSIONED_V2_FLASH_SIZE_BYTES), so an OSSM never refuses the board the
// dashboard picked for it. The size of the chip counts and not the running
// build, because some V2 boards still run the V1 partition layout.
inline const char *hardwareVariantFor(const std::uint32_t flashSizeBytes) {
    return flashSizeBytes >= 16U * 1024U * 1024U ? "v2" : "v1";
}

// The parts of a release that its signed provenance vouches for. They are
// read from the verified token, never from the dashboard's answer.
struct SignedRelease {
    std::string track;
    std::string deviceType;
    std::string hardwareVariant;
    std::string kind;
    std::string version;
    std::string buildSha;
    std::string applicationSha256;
    std::uint32_t applicationSizeBytes = 0;
};

// Why an offered update is not installed. An update is installed only when
// its signature verifies and covers exactly what the answer offers. The names
// are those of the Lockbox and the RADR.
enum class UpdateRefusal {
    NONE,
    // The answer carries no provenance token.
    MISSING_PROVENANCE,
    // The token is not signed by a trusted release key, or it names another
    // track, device type, version or build.
    INVALID_PROVENANCE,
    // The token is genuine but does not cover the offered application image.
    RELEASE_MISMATCH,
    // The answer asks for an image the signature does not cover.
    UNSIGNED_ARTIFACT,
    // The release was built for another board (V1 or V2).
    WRONG_HARDWARE,
    // A file is not in our release storage (FOREIGN_ARTIFACT_ADDRESS).
    FOREIGN_ADDRESS,
};

inline const char *describeUpdateRefusal(const UpdateRefusal refusal) {
    switch (refusal) {
        case UpdateRefusal::NONE:
            return "accepted";
        case UpdateRefusal::MISSING_PROVENANCE:
            return "the release has no signed provenance";
        case UpdateRefusal::INVALID_PROVENANCE:
            return "the release's provenance does not verify";
        case UpdateRefusal::RELEASE_MISMATCH:
            return "the signed provenance does not cover the offered image";
        case UpdateRefusal::UNSIGNED_ARTIFACT:
            return "the release asks for an image that is not signed";
        case UpdateRefusal::WRONG_HARDWARE:
            return "the release was built for other hardware";
        case UpdateRefusal::FOREIGN_ADDRESS:
            return FOREIGN_ARTIFACT_ADDRESS;
    }
    return "refused";
}

// The same as a short code for the dashboard (the "updateRefused" field of
// the /firmware report, docs/firmware-updates.md). Codes are never renamed.
inline const char *updateRefusalCode(const UpdateRefusal refusal) {
    switch (refusal) {
        case UpdateRefusal::NONE:
            return "";
        case UpdateRefusal::MISSING_PROVENANCE:
            return "missing-signature";
        case UpdateRefusal::INVALID_PROVENANCE:
            return "invalid-signature";
        case UpdateRefusal::RELEASE_MISMATCH:
            return "release-mismatch";
        case UpdateRefusal::UNSIGNED_ARTIFACT:
            return "unsigned-file";
        case UpdateRefusal::WRONG_HARDWARE:
            return "wrong-hardware";
        case UpdateRefusal::FOREIGN_ADDRESS:
            return "foreign-address";
    }
    return "refused";
}

// The one application image of an offer, or nullptr when it has none or more
// than one.
inline const Artifact *offeredApplication(const Decision &decision) {
    const Artifact *application = nullptr;
    for (std::size_t index = 0; index < decision.artifactCount; ++index) {
        if (decision.artifacts[index].role != "application") continue;
        if (application != nullptr) return nullptr;
        application = &decision.artifacts[index];
    }
    return application;
}

// Decides whether a verified signature covers an offered update. `release`
// holds the claims of a token whose signature has already been verified
// against a trusted release key. `hardwareVariant` is this OSSM's board. The
// signature of an OSSM release covers one image, the application, so an offer
// with any other file is refused.
inline UpdateRefusal checkSignedOffer(const DeviceReport &running,
                                      const Decision &decision,
                                      const std::string &hardwareVariant,
                                      const SignedRelease &release) {
    const Artifact *application = offeredApplication(decision);
    if (application == nullptr) return UpdateRefusal::RELEASE_MISMATCH;
    if (decision.artifactCount != 1) return UpdateRefusal::UNSIGNED_ARTIFACT;
    if (release.track != decision.assignedTrack ||
        release.deviceType != running.deviceType ||
        release.version != decision.nextHopVersion ||
        release.kind != decision.kind ||
        (!decision.buildSha.empty() &&
         !isSameBuild(release.buildSha, decision.buildSha)) ||
        !isSha256(release.applicationSha256) ||
        release.applicationSha256 != application->sha256 ||
        release.applicationSizeBytes != application->sizeBytes) {
        return UpdateRefusal::RELEASE_MISMATCH;
    }
    if (hardwareVariant.empty() || release.hardwareVariant != hardwareVariant) {
        return UpdateRefusal::WRONG_HARDWARE;
    }
    // An older version is accepted: a rollback set on the admin firmware page
    // is a signed release like any other.
    return UpdateRefusal::NONE;
}

}  // namespace firmware
