#ifndef OSSM_UTILS_HTTPS_CLIENT_HPP
#define OSSM_UTILS_HTTPS_CLIENT_HPP

#include <Arduino.h>
#include <esp_crt_bundle.h>
#include <esp_http_client.h>

#include <utility>
#include <vector>

#include "TlsGroups.h"

// The certificate bundle, offering the fast key exchange groups first.
#ifndef OSSM_CRT_BUNDLE_ATTACH
#define OSSM_CRT_BUNDLE_ATTACH firmware::tls::attachBundleFastGroups
#endif

using HttpsHeaders = std::vector<std::pair<const char *, String>>;

struct HttpsRequest {
    String url;
    String body;
    // For connecting, for sending and for the answer, each.
    uint32_t timeoutMs = 30000;
    const HttpsHeaders *headers = nullptr;
    // Asked about five times a second while the answer is awaited. False
    // gives the request up.
    bool (*keepWaiting)(void *context) = nullptr;
    void *context = nullptr;
};

struct HttpsAnswer {
    int status = 0;
    String body;
    String error;       // why there is no answer
    bool lost = false;  // because the connection was gone
};

/**
 * JSON POSTs over HTTPS with the certificate bundle. Callers must hold a
 * TlsSession.
 *
 * The connection stays open after a complete answer, and the next request to
 * the same server goes over it without a handshake. The server may have
 * closed it since: then that request fails with `lost`, connected() is false,
 * and the caller decides whether there is room for a new handshake.
 */
class HttpsJsonClient {
   public:
    HttpsJsonClient() = default;
    ~HttpsJsonClient() { close(); }
    HttpsJsonClient(const HttpsJsonClient &) = delete;
    HttpsJsonClient &operator=(const HttpsJsonClient &) = delete;

    // Whether the next request can do without a handshake.
    bool connected() const { return client_ != nullptr; }

    // Any HTTP status is an answer. False without one: `answer.error` says
    // why, and the connection is closed.
    bool post(const HttpsRequest &request, HttpsAnswer &answer) {
        answer = HttpsAnswer();
        const bool answered = prepare(request, answer) && send(request, answer) &&
                              awaitAnswer(request, answer) && read(answer);
        if (!answered) {
            answer.status = 0;
            close();
        } else if (request.headers != nullptr) {
            for (const auto &header : *request.headers) {
                esp_http_client_delete_header(client_, header.first);
            }
        }
        return answered;
    }

    void close() {
        if (client_ == nullptr) return;
        esp_http_client_close(client_);
        esp_http_client_cleanup(client_);
        client_ = nullptr;
    }

   private:
    static constexpr uint32_t kLookMs = 200;
    static constexpr size_t kMaxAnswerBytes = 8192;

    bool prepare(const HttpsRequest &request, HttpsAnswer &answer) {
        if (client_ != nullptr) {
            esp_http_client_set_timeout_ms(client_, static_cast<int>(request.timeoutMs));
            if (esp_http_client_set_url(client_, request.url.c_str()) != ESP_OK) {
                answer.error = "HTTPS address refused";
                return false;
            }
        } else {
            esp_http_client_config_t config = {};
            config.url = request.url.c_str();
            config.method = HTTP_METHOD_POST;
            config.timeout_ms = static_cast<int>(request.timeoutMs);
            // Both are allocated before the handshake, on top of its peak.
            // An answer is read in as many parts as it takes. The request's
            // headers must fit in one: the provenance token is the longest.
            config.buffer_size = 1024;
            config.buffer_size_tx = 2048;
            config.crt_bundle_attach = OSSM_CRT_BUNDLE_ATTACH;
            client_ = esp_http_client_init(&config);
            if (client_ == nullptr) {
                answer.error = "failed to initialize HTTPS client";
                return false;
            }
            esp_http_client_set_header(client_, "Content-Type", "application/json");
            esp_http_client_set_header(client_, "Accept-Encoding", "identity");
        }
        if (request.headers != nullptr) {
            for (const auto &header : *request.headers) {
                esp_http_client_set_header(client_, header.first, header.second.c_str());
            }
        }
        return true;
    }

    // Connects first when there is no connection.
    bool send(const HttpsRequest &request, HttpsAnswer &answer) {
        const int length = static_cast<int>(request.body.length());
        const esp_err_t opened = esp_http_client_open(client_, length);
        if (opened != ESP_OK) {
            answer.error = String("HTTPS open failed: ") + esp_err_to_name(opened);
            answer.lost = true;
            return false;
        }
        if (esp_http_client_write(client_, request.body.c_str(), length) != length) {
            answer.error = "HTTPS write failed";
            answer.lost = true;
            return false;
        }
        return true;
    }

    // Waits in short looks, so the caller can draw meanwhile, or stop
    // waiting: the library cannot abort a request from another task.
    bool awaitAnswer(const HttpsRequest &request, HttpsAnswer &answer) {
        esp_http_client_set_timeout_ms(client_, static_cast<int>(kLookMs));
        const uint32_t beganMs = millis();
        for (;;) {
            const uint32_t lookMs = millis();
            if (esp_http_client_fetch_headers(client_) >= 0) break;
            const uint32_t nowMs = millis();
            // Nothing received and the connection lost both end a look with
            // the same result. Only the first takes the look's whole time.
            if (nowMs - lookMs < kLookMs / 2) {
                answer.error = "HTTPS connection lost";
                answer.lost = true;
                return false;
            }
            if (nowMs - beganMs >= request.timeoutMs) {
                answer.error = "no HTTPS answer in time";
                return false;
            }
            if (request.keepWaiting != nullptr && !request.keepWaiting(request.context)) {
                answer.error = "HTTPS request given up";
                return false;
            }
        }
        esp_http_client_set_timeout_ms(client_, static_cast<int>(request.timeoutMs));
        return true;
    }

    bool read(HttpsAnswer &answer) {
        answer.status = esp_http_client_get_status_code(client_);
        char part[512];
        int length = 0;
        while ((length = esp_http_client_read(client_, part, sizeof(part) - 1)) > 0) {
            if (answer.body.length() + length > kMaxAnswerBytes) {
                answer.error = "HTTPS response too large";
                answer.body = "";
                return false;
            }
            part[length] = '\0';
            answer.body += part;
        }
        if (length < 0 || !esp_http_client_is_complete_data_received(client_)) {
            answer.error = "HTTPS answer cut off";
            return false;
        }
        return true;
    }

    esp_http_client_handle_t client_ = nullptr;
};

#endif  // OSSM_UTILS_HTTPS_CLIENT_HPP
