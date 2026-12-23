#include <map>
#include <string>
#include <vector>

// ArduinoFake defines macros such as round and abs. Load the standard
// library headers first so these macros do not affect their declarations.
#include <ArduinoFake.h>
#include <unity.h>

#define OSSM_CRT_BUNDLE_ATTACH nullptr
#include "utils/https_client.hpp"

using namespace fakeit;

// The server and the connection to it, as the library sees them.
struct FakeHttpClient {
    std::string url;
    int timeoutMs = 0;
    bool connected = false;
    bool complete = false;
    std::map<std::string, std::string> headers;
};

namespace {

uint32_t clockMs = 0;

struct Reply {
    int status = 200;
    std::string body;
    uint32_t afterMs = 100;   // from the request to its headers
    bool lost = false;        // the connection breaks instead
    bool cutOff = false;      // the body ends early
};

struct Sent {
    std::string url;
    std::string body;
    std::map<std::string, std::string> headers;
};

struct Server {
    std::vector<Reply> replies;
    std::vector<Sent> sent;
    int handshakes = 0;
    int clients = 0;  // created and not yet freed
    uint32_t handshakeMs = 1500;
    bool refuses = false;
    // The server closed the idle connection: the next request finds out when
    // it looks for the answer.
    bool closedIdle = false;
    uint32_t askedAtMs = 0;
    std::size_t read = 0;
};
Server server;

const Reply &reply() { return server.replies.at(server.sent.size() - 1); }

HttpsRequest request(const char *path, uint32_t timeoutMs = 10000) {
    HttpsRequest out;
    out.url = (std::string("https://dashboard.test") + path).c_str();
    out.body = "{\"mac\":\"24:6F:28:AA:BB:CC\"}";
    out.timeoutMs = timeoutMs;
    return out;
}

}  // namespace

const char *esp_err_to_name(esp_err_t code) { return code == ESP_OK ? "ESP_OK" : "ESP_FAIL"; }

esp_http_client_handle_t esp_http_client_init(const esp_http_client_config_t *config) {
    auto *client = new FakeHttpClient;
    client->url = config->url;
    client->timeoutMs = config->timeout_ms;
    ++server.clients;
    return client;
}
esp_err_t esp_http_client_set_url(esp_http_client_handle_t client, const char *url) {
    client->url = url;
    return ESP_OK;
}
esp_err_t esp_http_client_set_timeout_ms(esp_http_client_handle_t client, int timeout_ms) {
    client->timeoutMs = timeout_ms;
    return ESP_OK;
}
esp_err_t esp_http_client_set_header(esp_http_client_handle_t client, const char *key,
                                     const char *value) {
    client->headers[key] = value;
    return ESP_OK;
}
esp_err_t esp_http_client_delete_header(esp_http_client_handle_t client, const char *key) {
    client->headers.erase(key);
    return ESP_OK;
}
esp_err_t esp_http_client_open(esp_http_client_handle_t client, int) {
    if (!client->connected) {
        if (server.refuses) return ESP_FAIL;
        ++server.handshakes;
        clockMs += server.handshakeMs;
        client->connected = true;
        server.closedIdle = false;
    }
    server.sent.push_back({client->url, "", client->headers});
    server.askedAtMs = clockMs;
    server.read = 0;
    client->complete = false;
    return ESP_OK;
}
int esp_http_client_write(esp_http_client_handle_t, const char *buffer, int len) {
    server.sent.back().body.append(buffer, len);
    return len;
}
int esp_http_client_fetch_headers(esp_http_client_handle_t client) {
    if (server.closedIdle || reply().lost) return ESP_FAIL;  // at once
    const uint32_t waitedMs = clockMs - server.askedAtMs;
    if (waitedMs + client->timeoutMs < reply().afterMs) {
        clockMs += client->timeoutMs;
        return ESP_FAIL;
    }
    if (waitedMs < reply().afterMs) clockMs = server.askedAtMs + reply().afterMs;
    return static_cast<int>(reply().body.size());
}
int esp_http_client_get_status_code(esp_http_client_handle_t) { return reply().status; }
int esp_http_client_read(esp_http_client_handle_t client, char *buffer, int len) {
    const std::string &body = reply().body;
    const std::size_t end = reply().cutOff ? body.size() / 2 : body.size();
    const std::size_t part = std::min(end - server.read, static_cast<std::size_t>(len));
    memcpy(buffer, body.data() + server.read, part);
    server.read += part;
    client->complete = server.read == body.size();
    return static_cast<int>(part);
}
bool esp_http_client_is_complete_data_received(esp_http_client_handle_t client) {
    return client->complete;
}
esp_err_t esp_http_client_close(esp_http_client_handle_t client) {
    client->connected = false;
    return ESP_OK;
}
esp_err_t esp_http_client_cleanup(esp_http_client_handle_t client) {
    --server.clients;
    delete client;
    return ESP_OK;
}

void setUp() {
    server = Server();
    clockMs = 4294960000u;  // the clock wraps soon after
    ArduinoFakeReset();
    When(Method(ArduinoFake(), millis)).AlwaysDo([]() -> unsigned long { return clockMs; });
}
void tearDown() { TEST_ASSERT_EQUAL_MESSAGE(0, server.clients, "a client was never freed"); }

void test_requests_to_one_server_share_a_handshake() {
    server.replies = {{200, "{\"code\":\"A3F9XC\"}"}, {418, "{\"status\":\"waiting\"}"}, {200, "{}"}};
    HttpsHeaders provenance = {{"X-Provenance", "abc"}};
    {
        HttpsJsonClient client;
        TEST_ASSERT_FALSE(client.connected());
        HttpsAnswer answer;
        HttpsRequest first = request("/api/ossm/v2/pairing", 15000);
        first.headers = &provenance;
        TEST_ASSERT_TRUE(client.post(first, answer));
        TEST_ASSERT_EQUAL(200, answer.status);
        TEST_ASSERT_EQUAL_STRING("{\"code\":\"A3F9XC\"}", answer.body.c_str());
        TEST_ASSERT_TRUE(client.connected());

        // Any status is an answer.
        TEST_ASSERT_TRUE(client.post(request("/api/ossm/v2/is-paired"), answer));
        TEST_ASSERT_EQUAL(418, answer.status);
        TEST_ASSERT_EQUAL_STRING("{\"status\":\"waiting\"}", answer.body.c_str());
        TEST_ASSERT_TRUE(client.post(request("/api/ossm/v2/is-paired"), answer));
    }
    TEST_ASSERT_EQUAL(1, server.handshakes);
    TEST_ASSERT_EQUAL(3, server.sent.size());
    TEST_ASSERT_EQUAL_STRING("https://dashboard.test/api/ossm/v2/is-paired",
                             server.sent[1].url.c_str());
    TEST_ASSERT_EQUAL_STRING("{\"mac\":\"24:6F:28:AA:BB:CC\"}", server.sent[1].body.c_str());
    // A header of one request is not sent with the next.
    TEST_ASSERT_EQUAL(1, server.sent[0].headers.count("X-Provenance"));
    TEST_ASSERT_EQUAL(0, server.sent[1].headers.count("X-Provenance"));
    TEST_ASSERT_EQUAL_STRING("application/json", server.sent[1].headers["Content-Type"].c_str());
}

void test_a_connection_the_server_closed_is_an_error_and_the_next_request_connects() {
    server.replies = {{200, "{}"}, {418, "{}"}, {418, "{}"}};
    HttpsJsonClient client;
    HttpsAnswer answer;
    TEST_ASSERT_TRUE(client.post(request("/a"), answer));
    server.closedIdle = true;
    TEST_ASSERT_FALSE(client.post(request("/b"), answer));
    TEST_ASSERT_EQUAL(0, answer.status);
    TEST_ASSERT_EQUAL_STRING("HTTPS connection lost", answer.error.c_str());
    TEST_ASSERT_TRUE(answer.lost);
    // The caller looks at the heap here: a new handshake is needed.
    TEST_ASSERT_FALSE(client.connected());
    TEST_ASSERT_EQUAL(1, server.handshakes);
    TEST_ASSERT_TRUE(client.post(request("/b"), answer));
    TEST_ASSERT_EQUAL(2, server.handshakes);
    TEST_ASSERT_EQUAL(0, answer.error.length());
}

void test_no_answer_ends_after_the_requests_own_time() {
    server.replies = {{200, "{}", 60000}};
    HttpsJsonClient client;
    HttpsAnswer answer;
    TEST_ASSERT_FALSE(client.post(request("/slow", 10000), answer));
    TEST_ASSERT_EQUAL_STRING("no HTTPS answer in time", answer.error.c_str());
    TEST_ASSERT_FALSE(answer.lost);
    const uint32_t waitedMs = clockMs - server.askedAtMs;
    TEST_ASSERT_GREATER_OR_EQUAL(10000, waitedMs);
    TEST_ASSERT_LESS_THAN(10400, waitedMs);
    TEST_ASSERT_FALSE(client.connected());
}

void test_the_caller_draws_while_it_waits_and_can_give_up() {
    server.replies = {{200, "{}", 2100}, {200, "{}", 60000}};
    HttpsJsonClient client;
    HttpsAnswer answer;
    int looks = 0;
    HttpsRequest waiting = request("/a");
    waiting.context = &looks;
    waiting.keepWaiting = [](void *context) {
        ++*static_cast<int *>(context);
        return true;
    };
    TEST_ASSERT_TRUE(client.post(waiting, answer));
    TEST_ASSERT_EQUAL(10, looks);  // every 200 ms of 2,100

    looks = 0;
    waiting.keepWaiting = [](void *context) { return ++*static_cast<int *>(context) < 3; };
    TEST_ASSERT_FALSE(client.post(waiting, answer));
    TEST_ASSERT_EQUAL_STRING("HTTPS request given up", answer.error.c_str());
    TEST_ASSERT_FALSE(answer.lost);
    TEST_ASSERT_EQUAL(600, clockMs - server.askedAtMs);
    // Its answer may still come: never read it as the next request's.
    TEST_ASSERT_FALSE(client.connected());
}

void test_a_broken_or_oversized_answer_is_an_error() {
    server.replies = {{200, "{\"status\":\"paired\"}", 100, false, true},
                      {200, std::string(9000, 'x')},
                      {200, "{}", 100, true},
                      {500, ""}};
    HttpsJsonClient client;
    HttpsAnswer answer;
    TEST_ASSERT_FALSE(client.post(request("/a"), answer));
    TEST_ASSERT_EQUAL_STRING("HTTPS answer cut off", answer.error.c_str());
    TEST_ASSERT_EQUAL(0, answer.status);
    TEST_ASSERT_FALSE(client.post(request("/a"), answer));
    TEST_ASSERT_EQUAL_STRING("HTTPS response too large", answer.error.c_str());
    TEST_ASSERT_EQUAL(0, answer.body.length());
    TEST_ASSERT_FALSE(client.post(request("/a"), answer));
    TEST_ASSERT_EQUAL_STRING("HTTPS connection lost", answer.error.c_str());
    // A status without a body is an answer.
    TEST_ASSERT_TRUE(client.post(request("/a"), answer));
    TEST_ASSERT_EQUAL(500, answer.status);
}

void test_a_server_that_cannot_be_reached_is_an_error() {
    server.refuses = true;
    HttpsJsonClient client;
    HttpsAnswer answer;
    TEST_ASSERT_FALSE(client.post(request("/a"), answer));
    TEST_ASSERT_EQUAL_STRING("HTTPS open failed: ESP_FAIL", answer.error.c_str());
    TEST_ASSERT_FALSE(client.connected());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_requests_to_one_server_share_a_handshake);
    RUN_TEST(test_a_connection_the_server_closed_is_an_error_and_the_next_request_connects);
    RUN_TEST(test_no_answer_ends_after_the_requests_own_time);
    RUN_TEST(test_the_caller_draws_while_it_waits_and_can_give_up);
    RUN_TEST(test_a_broken_or_oversized_answer_is_an_error);
    RUN_TEST(test_a_server_that_cannot_be_reached_is_an_error);
    return UNITY_END();
}
