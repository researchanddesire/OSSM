#pragma once

#include "ArtifactParts.h"
#include "FirmwareUpdateProtocol.h"
#include "FirmwareProvenance.h"
#include "TlsGroups.h"

#if defined(ARDUINO_ARCH_ESP32)

#include <Arduino.h>
#include <Update.h>
#include "bench_update.h"
#include <esp_crt_bundle.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_log.h>
#include <mbedtls/sha256.h>

#include <optional>

#include "IdleBreaks.h"

// The certificate bundle, offering the fast key exchange groups first
// (TlsGroups.h): the check and the downloads.
#define FIRMWARE_CRT_BUNDLE_ATTACH firmware::tls::attachBundleFastGroups

namespace firmware {

inline bool postCheck(const char *apiBaseUrl, const DeviceReport &report,
                      Decision &decision, String &error) {
    String url = apiBaseUrl;
    if (url.endsWith("/")) url.remove(url.length() - 1);
    url += "/api/firmware/v1/check";
    const std::string body = serializeReport(report);

    esp_http_client_config_t config = {};
    config.url = url.c_str();
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 30000;
    config.buffer_size = 4096;
    config.buffer_size_tx = 2048;
    config.crt_bundle_attach = FIRMWARE_CRT_BUNDLE_ATTACH;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (client == nullptr) {
        error = "failed to initialize HTTPS client";
        return false;
    }
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Accept-Encoding", "identity");
    esp_http_client_set_header(client, "X-RAD-Firmware-Provenance-Capability",
                               "1");
    if (!report.firmwareProvenance.empty()) {
        const std::string provenanceId =
            provenance::tokenId(report.firmwareProvenance);
        esp_http_client_set_header(client, "X-RAD-Firmware-Provenance",
                                   report.firmwareProvenance.c_str());
        esp_http_client_set_header(client, "X-RAD-Firmware-Provenance-ID",
                                   provenanceId.c_str());
    }
    if (!report.firmwareHash.empty())
        esp_http_client_set_header(client, "X-RAD-Firmware-Image-SHA256",
                                   report.firmwareHash.c_str());

    bool success = false;
    if (!bench::offline &&
        (esp_http_client_open(client, body.size()) != ESP_OK ||
         esp_http_client_write(client, body.data(), body.size()) !=
             static_cast<int>(body.size()))) {
        error = "firmware check request failed";
    } else {
        if (!bench::offline) esp_http_client_fetch_headers(client);
        const int status = bench::offline ? 200 : esp_http_client_get_status_code(client);
        String response;
        char buffer[512];
        int read = 0;
        while (!bench::offline && (read = esp_http_client_read(client, buffer, sizeof(buffer))) > 0) {
            if (response.length() + read > 32768) {
                error = "firmware response is too large";
                response.clear();
                break;
            }
            response.concat(buffer, read);
        }
        bench::answer(response);
        if (status != 200) {
            error = "firmware check returned HTTP " + String(status);
        } else if (!response.isEmpty()) {
            std::string parseError;
            success = parseDecision(response.c_str(), report.deviceType,
                                    decision, parseError);
            if (!success) error = parseError.c_str();
        }
    }

    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    if (success) {
        std::string validationError;
        if (!validateDecisionForReport(report, decision, validationError)) {
            error = validationError.c_str();
            return false;
        }
    }
    return success;
}

inline std::string sha256Hex(const unsigned char digest[32]) {
    static const char HEX_DIGITS[] = "0123456789abcdef";
    std::string output(64, '0');
    for (std::size_t index = 0; index < 32; ++index) {
        output[index * 2] = HEX_DIGITS[(digest[index] >> 4) & 0x0f];
        output[index * 2 + 1] = HEX_DIGITS[digest[index] & 0x0f];
    }
    return output;
}

// The connection that loads an image, part after part. It stays open in
// between: opening it takes 12 to 14 s at 160 MHz (Test Rig, 2026-12-24).
class ArtifactConnection {
  public:
    // Internal RAM that has to be free before a connection is opened, and the
    // largest block of it. Opening one took 23.6 to 25.8 KB at its peak, and
    // 30 KB once, when a Bluetooth client connected in the same moment (Test
    // Rig, 2026-12-24). A failed allocation in the Bluetooth stack can restart
    // the OSSM, so less than this is not tried, not even after a break. By then
    // Update holds 4 KB more than before the first connection, and it has no
    // way to give them back.
    static constexpr std::size_t FREE_TO_OPEN = 28 * 1024;
    static constexpr std::size_t BLOCK_TO_OPEN = 4 * 1024;

    explicit ArtifactConnection(const std::string &url) {
        config_.url = url.c_str();
        config_.method = HTTP_METHOD_GET;
        config_.timeout_ms = 15000;
        // Holds the headers of an answer. What it reads beyond them is kept in
        // a block of its own until it is asked for.
        config_.buffer_size = 2048;
        config_.crt_bundle_attach = FIRMWARE_CRT_BUNDLE_ATTACH;
        config_.event_handler = onEvent;
        config_.user_data = this;
        // One line for each part otherwise.
        esp_log_level_set("HTTP_CLIENT", ESP_LOG_WARN);
    }
    ~ArtifactConnection() { close(); }
    ArtifactConnection(const ArtifactConnection &) = delete;
    ArtifactConnection &operator=(const ArtifactConnection &) = delete;

    bool isOpen() const {
        if (bench::fileAt != 0) return fileNext_ != UINT32_MAX;
        return client_ != nullptr && !lastAnswer_;
    }

    bool mayOpen() const {
        return heap_caps_get_free_size(MEMORY) >= FREE_TO_OPEN &&
               heap_caps_get_largest_free_block(MEMORY) >= BLOCK_TO_OPEN;
    }

    std::size_t room() const {
        const std::size_t free = heap_caps_get_free_size(MEMORY);
        const std::size_t largest = heap_caps_get_largest_free_block(MEMORY);
        const std::size_t keep = bench::keep(KEEP_FREE);
        return bench::thrown.room(std::min(largest, free > keep ? free - keep : 0));
    }

    parts::Answer ask(const parts::Range &range) {
        parts::Answer answer;
        if (bench::fileAt != 0) {
            fileNext_ = range.first;
            snprintf(contentRange_, sizeof(contentRange_), "bytes %lu-%lu/%lu",
                     static_cast<unsigned long>(range.first), static_cast<unsigned long>(range.last),
                     static_cast<unsigned long>(bench::fileSize));
            answer.status = 206;
            answer.length = range.length();
            answer.contentRange = contentRange_;
            return answer;
        }
        std::optional<IdleBreaks> breaks;
        if (!isOpen()) {
            close();
            if (bench::rests) breaks.emplace();
            client_ = esp_http_client_init(&config_);
            if (client_ == nullptr) return answer;
            esp_http_client_set_header(client_, "Accept-Encoding", "identity");
        }
        char bytes[40];
        snprintf(bytes, sizeof(bytes), "bytes=%lu-%lu",
                 static_cast<unsigned long>(range.first),
                 static_cast<unsigned long>(range.last));
        contentRange_[0] = '\0';
        // On an open connection this only sends the next request.
        if (esp_http_client_set_header(client_, "Range", bytes) != ESP_OK ||
            esp_http_client_open(client_, 0) != ESP_OK) {
            return answer;
        }
        breaks.reset();
        const std::int64_t length = esp_http_client_fetch_headers(client_);
        if (length < 0) {
            answer.status = parts::NO_ANSWER;
            return answer;
        }
        answer.status = esp_http_client_get_status_code(client_);
        answer.length = length;
        answer.contentRange = contentRange_;
        return answer;
    }

    int read(unsigned char *bytes, std::size_t size) {
        if (bench::fileAt != 0) {
            const int got = bench::readFile(fileNext_, bytes, size);
            fileNext_ += got > 0 ? got : 0;
            return got;
        }
        return esp_http_client_read(client_, reinterpret_cast<char *>(bytes),
                                    size);
    }

    void close() {
        lastAnswer_ = false;
        fileNext_ = UINT32_MAX;
        if (client_ == nullptr) return;
        esp_http_client_close(client_);
        esp_http_client_cleanup(client_);
        client_ = nullptr;
    }

    std::uint32_t now() const { return millis(); }

    void pause(std::uint32_t ms, const parts::Result &result) {
        ESP_LOGW("ARTIFACT", "%s at byte %lu (HTTP %d), trying again in %lu ms",
                 result.error, static_cast<unsigned long>(result.bytes),
                 result.status, static_cast<unsigned long>(ms));
        delay(ms);
    }

  private:
    static constexpr std::uint32_t MEMORY =
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    // Left to the rest of the firmware while an answer is held.
    static constexpr std::size_t KEEP_FREE = 6 * 1024;

    static esp_err_t onEvent(esp_http_client_event_t *event) {
        auto &self = *static_cast<ArtifactConnection *>(event->user_data);
        // esp_http_client_read() waits until it has all the bytes it was asked
        // for, and for each of them as long as timeout_ms. When the time for
        // the whole image is over, it gets only what is there already.
        if (self.now() - self.started_ >= parts::LONGEST_MS)
            esp_http_client_set_timeout_ms(event->client, 1);
        if (event->event_id != HTTP_EVENT_ON_HEADER) return ESP_OK;
        if (parts::sameText(event->header_key, "Content-Range")) {
            snprintf(self.contentRange_, sizeof(self.contentRange_), "%s",
                     event->header_value);
        } else if (parts::sameText(event->header_key, "Connection")) {
            self.lastAnswer_ = parts::sameText(event->header_value, "close");
        }
        return ESP_OK;
    }

    esp_http_client_config_t config_ = {};
    esp_http_client_handle_t client_ = nullptr;
    char contentRange_[48] = "";
    bool lastAnswer_ = false;  // the server closes after this one
    std::uint32_t fileNext_ = UINT32_MAX;
    const std::uint32_t started_ = now();
};

// `beforeSwitch` runs when the whole image is in flash and right, before the
// OSSM can start from it.
inline bool installStreamedArtifact(const Artifact &artifact, int updateCommand,
                                    String &error, void (*beforeSwitch)() = nullptr) {
    mbedtls_sha256_context sha;
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts_ret(&sha, 0);
    std::uint32_t total = 0;
    parts::Result result;
    {
        ArtifactConnection connection(artifact.url);
        result = parts::load(
            connection, artifact.sizeBytes,
            [&](unsigned char *buffer, std::size_t read) {
                // Not before the first answer is right. The connection is open
                // by then: it needs the memory more than Update's buffer does.
                if (total == 0 &&
                    !bench::thrown.begin(artifact.sizeBytes, updateCommand)) {
                    // It names every reason but one: no block for its buffer.
                    error = Update.hasError()
                                ? "update partition rejected artifact"
                                : "low-memory: no block for Update's buffer";
                    return false;
                }
                if (total + read > artifact.sizeBytes ||
                    bench::thrown.write(buffer, read) != read) {
                    error = "artifact write failed";
                    return false;
                }
                mbedtls_sha256_update_ret(&sha, buffer, read);
                total += read;
                return true;
            });
    }
    unsigned char digest[32] = {};
    mbedtls_sha256_finish_ret(&sha, digest);
    mbedtls_sha256_free(&sha);
    ESP_LOGW("ARTIFACT", "%lu of %lu bytes in %lu requests, %lu failed",
             static_cast<unsigned long>(total),
             static_cast<unsigned long>(artifact.sizeBytes),
             static_cast<unsigned long>(result.requests),
             static_cast<unsigned long>(result.failures));

    if (result.error != nullptr || total != artifact.sizeBytes) {
        if (error.isEmpty()) {
            error = String(result.error != nullptr ? result.error
                                                   : parts::INCOMPLETE) +
                    " (HTTP " + String(result.status) + ")";
        }
        bench::thrown.abort();
        return false;
    }
    if (sha256Hex(digest) != artifact.sha256) {
        error = "artifact SHA-256 mismatch";
        bench::thrown.abort();
        return false;
    }
    if (beforeSwitch != nullptr && bench::fileAt != 0) beforeSwitch();
    if (!bench::thrown.end(true)) {
        error = "artifact finalization failed";
        return false;
    }
    return true;
}

// Installs the one application image of a verified offer. The signed
// provenance covers only that image, so `signedApplicationSha256` (from
// provenance::stageUpdate) must name it, and an offer with any other file, a
// filesystem included, is refused before anything is downloaded. The download
// itself is checked against the same hash before the OSSM can start from it.
inline bool installSignedApplication(const Decision &decision,
                                     const std::string &signedApplicationSha256,
                                     String &error,
                                     void (*beforeSwitch)() = nullptr) {
    const Artifact *offered = offeredApplication(decision);
    if (offered == nullptr) {
        error = "release has no application artifact";
        return false;
    }
    if (decision.artifactCount != 1) {
        error = "release has a file its signature does not cover";
        return false;
    }
    // A copy: what is checked here is what is downloaded and compared, even
    // if the offer changes in the meantime.
    const Artifact application = *offered;
    if (!isSha256(signedApplicationSha256) ||
        application.sha256 != signedApplicationSha256) {
        error = "application image is not the signed image";
        return false;
    }
    return installStreamedArtifact(application, U_FLASH, error, beforeSwitch);
}

}  // namespace firmware

#endif
