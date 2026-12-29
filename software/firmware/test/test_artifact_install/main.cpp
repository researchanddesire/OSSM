// The install function of the firmware itself, on a computer: the headers next
// to this file stand in for the HTTP client, the flash and SHA-256, and the
// storage of test_artifact_parts answers.

#include "arduino_core.h"

#include <unity.h>

#include <map>
#include <string>

// Their parts for the ESP32 are not under test here.
#include "FirmwareProvenance.h"
#include "TlsGroups.h"
#define ARDUINO_ARCH_ESP32 1
#include "esp_http_client.h"
namespace firmware::provenance {
inline std::string tokenId(const std::string &) { return {}; }
}  // namespace firmware::provenance
namespace firmware::tls {
inline esp_err_t attachBundleFastGroups(void *) { return ESP_OK; }
}  // namespace firmware::tls
#include "FirmwareUpdateRuntime.h"

#include "../test_artifact_parts/storage.h"

using firmware::Artifact;
using firmware::installStreamedArtifact;
using firmware::sha256Hex;

namespace {

constexpr std::uint32_t RELEASE = 2191296;  // firmware 1.0.81 for V2

Storage *storage = nullptr;
int clients = 0;      // made so far
int clientsLeft = 0;  // and not cleaned up
std::size_t largestIdle = 14848;  // the largest free block without one

// The core that the install task shares with the idle task, in microseconds.
struct Core {
    std::uint64_t now = 0;
    std::uint64_t withoutIdle = 0;  // the longest time the idle task had no turn
    UBaseType_t priority = 1;       // of the install task
    int timers = 0;
    esp_timer *due = nullptr;

    // The install task computes without a wait.
    void compute(std::uint64_t us);
} core;

std::string sha256Of(const std::vector<unsigned char> &bytes) {
    mbedtls_sha256_context sha;
    unsigned char digest[32];
    mbedtls_sha256_starts_ret(&sha, 0);
    mbedtls_sha256_update_ret(&sha, bytes.data(), bytes.size());
    mbedtls_sha256_finish_ret(&sha, digest);
    return sha256Hex(digest);
}

bool install(Storage &from, const std::string &sha256, String &error) {
    storage = &from;
    Update = {};
    clients = clientsLeft = 0;
    core = {};
    largestIdle = 14848;
    Artifact artifact;
    artifact.role = "application";
    artifact.url = "https://example.com/firmware.bin";
    artifact.sha256 = sha256;
    artifact.sizeBytes = from.image.size();
    const bool installed = installStreamedArtifact(artifact, U_FLASH, error);
    TEST_ASSERT_EQUAL_INT(0, clientsLeft);
    TEST_ASSERT_EQUAL_INT(0, core.timers);
    TEST_ASSERT_EQUAL_UINT(1, core.priority);
    TEST_ASSERT_EQUAL(installed, error.isEmpty());
    TEST_ASSERT_EQUAL_INT(installed ? 1 : 0, Update.finished);
    return installed;
}

bool install(Storage &from, String &error) {
    return install(from, sha256Of(from.image), error);
}

}  // namespace

// --- Stand-ins ---------------------------------------------------------------

UpdateClass Update;

std::uint32_t millis() { return storage->now(); }
void delay(std::uint32_t ms) {
    storage->pause(ms, {"waits", 0, 0, 0, 0});
}
// A client keeps its memory until it is cleaned up.
std::size_t heap_caps_get_free_size(std::uint32_t) {
    return clientsLeft > 0 ? storage->memory + 20000
                           : storage->idle - Update.held;
}
std::size_t heap_caps_get_largest_free_block(std::uint32_t) {
    return clientsLeft > 0 ? storage->memory : largestIdle;
}

struct esp_timer {
    esp_timer_create_args_t args;
    std::uint64_t at;
};

esp_err_t esp_timer_create(const esp_timer_create_args_t *args,
                           esp_timer_handle_t *timer) {
    ++core.timers;
    *timer = new esp_timer{*args, 0};
    return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t timer, std::uint64_t us) {
    TEST_ASSERT_NULL(core.due);
    timer->at = core.now + us;
    core.due = timer;
    return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t timer) {
    TEST_ASSERT_TRUE(core.due == timer);
    core.due = nullptr;
    return ESP_OK;
}
esp_err_t esp_timer_delete(esp_timer_handle_t timer) {
    TEST_ASSERT_NULL(core.due);
    --core.timers;
    delete timer;
    return ESP_OK;
}

TaskHandle_t xTaskGetCurrentTaskHandle() { return &core; }
UBaseType_t uxTaskPriorityGet(TaskHandle_t) { return core.priority; }
void vTaskPrioritySet(TaskHandle_t task, UBaseType_t priority) {
    TEST_ASSERT_TRUE(task == &core);
    core.priority = priority;
}

void Core::compute(std::uint64_t us) {
    std::uint64_t lastIdle = now;
    for (const std::uint64_t end = now + us; now < end; now += 1000) {
        if (due != nullptr && now >= due->at) {
            const esp_timer *timer = due;
            due = nullptr;
            timer->args.callback(timer->args.arg);
        }
        if (priority == tskIDLE_PRIORITY) lastIdle = now;
        withoutIdle = std::max(withoutIdle, now - lastIdle);
    }
}

struct esp_http_client {
    esp_http_client_config_t config;
    std::string url;
    std::map<std::string, std::string> headers;
    firmware::parts::Answer answer;
    std::int64_t unread = 0;

    void event(const char *key, const char *value) {
        std::string k = key, v = value;
        esp_http_client_event_t event{HTTP_EVENT_ON_HEADER, this,
                                      config.user_data, &k[0], &v[0]};
        config.event_handler(&event);
    }
    void data() {
        esp_http_client_event_t event{HTTP_EVENT_ON_DATA, this,
                                      config.user_data, nullptr, nullptr};
        config.event_handler(&event);
    }
};

esp_http_client_handle_t esp_http_client_init(
    const esp_http_client_config_t *config) {
    ++clients;
    ++clientsLeft;
    auto *client = new esp_http_client();
    client->config = *config;
    client->url = config->url;
    return client;
}

esp_err_t esp_http_client_set_header(esp_http_client_handle_t client,
                                     const char *key, const char *value) {
    client->headers[key] = value;
    return ESP_OK;
}

esp_err_t esp_http_client_open(esp_http_client_handle_t client, int) {
    TEST_ASSERT_EQUAL_STRING("https://example.com/firmware.bin",
                             client->url.c_str());
    TEST_ASSERT_EQUAL_STRING("identity",
                             client->headers["Accept-Encoding"].c_str());
    unsigned long first = 0, last = 0;
    char end = 0;
    TEST_ASSERT_EQUAL_INT(
        2, sscanf(client->headers["Range"].c_str(), "bytes=%lu-%lu%c", &first,
                  &last, &end));
    const int connections = storage->connections;
    client->answer = storage->ask({static_cast<std::uint32_t>(first),
                                   static_cast<std::uint32_t>(last)});
    // The certificate of a new connection.
    if (storage->connections != connections) core.compute(4200 * 1000);
    return client->answer.status == firmware::parts::NOT_CONNECTED ? ESP_FAIL
                                                                   : ESP_OK;
}

int esp_http_client_fetch_headers(esp_http_client_handle_t client) {
    if (client->answer.status == firmware::parts::NO_ANSWER) return -1;
    client->unread = client->answer.length;
    client->event("content-type", "application/octet-stream");
    if (client->answer.contentRange[0] != '\0')
        client->event("content-range", client->answer.contentRange);
    client->event("Connection", storage->isOpen() ? "keep-alive" : "close");
    return client->answer.length;
}

int esp_http_client_get_status_code(esp_http_client_handle_t client) {
    return client->answer.status;
}

esp_err_t esp_http_client_set_timeout_ms(esp_http_client_handle_t client,
                                         int ms) {
    client->config.timeout_ms = ms;
    return ESP_OK;
}

// As the library has it: it waits until it has all the bytes it was asked for,
// or until none came for as long as the timeout.
int esp_http_client_read(esp_http_client_handle_t client, char *bytes,
                         int size) {
    int count = 0;
    while (count < size && client->unread > 0) {
        const std::uint32_t timeout = client->config.timeout_ms;
        if (storage->trickleMs > timeout) {
            storage->wait(timeout);
            return count;
        }
        const int read = storage->read(
            reinterpret_cast<unsigned char *>(bytes) + count, size - count);
        if (read <= 0) return count > 0 ? count : read;
        count += read;
        client->unread -= read;
        client->data();
    }
    return count;
}

int esp_http_client_write(esp_http_client_handle_t, const char *, int) {
    return -1;  // only the check for an update writes
}

esp_err_t esp_http_client_close(esp_http_client_handle_t) {
    storage->close();
    return ESP_OK;
}

esp_err_t esp_http_client_cleanup(esp_http_client_handle_t client) {
    --clientsLeft;
    delete client;
    return ESP_OK;
}

// --- Tests -------------------------------------------------------------------

void setUp() {}
void tearDown() {}

void test_the_checksum_is_the_real_one() {
    TEST_ASSERT_EQUAL_STRING(
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
        sha256Of({'a', 'b', 'c'}).c_str());
}

void test_a_release_is_installed_with_6_kb_in_one_block() {
    Storage from(RELEASE);
    String error;
    TEST_ASSERT_TRUE(install(from, error));
    TEST_ASSERT_TRUE(Update.bytes == from.image);
    TEST_ASSERT_EQUAL_INT(1, Update.begun);
    TEST_ASSERT_EQUAL_INT(0, Update.aborted);
    TEST_ASSERT_EQUAL_INT(1, clients);
    TEST_ASSERT_EQUAL_INT(1, from.connections);
    TEST_ASSERT_TRUE(from.largestBlock <= 6 * 1024);
}

void test_a_wrong_checksum_installs_nothing() {
    Storage from(100000);
    const std::string sha256 = sha256Of(from.image);
    from.image[99999] ^= 1;
    String error;
    TEST_ASSERT_FALSE(install(from, sha256, error));
    TEST_ASSERT_EQUAL_STRING("artifact SHA-256 mismatch", error.c_str());
    TEST_ASSERT_EQUAL_UINT32(100000, Update.bytes.size());
    TEST_ASSERT_EQUAL_INT(1, Update.aborted);
}

void test_a_broken_connection_is_replaced_by_a_new_one() {
    Storage from(100000);
    from.fault = [](std::size_t request, Storage::Fault &f) {
        if (request == 5) f.breaks = 100;
        if (request == 9) f.last = true;
    };
    String error;
    TEST_ASSERT_TRUE(install(from, error));
    TEST_ASSERT_TRUE(Update.bytes == from.image);
    TEST_ASSERT_EQUAL_INT(1, Update.begun);
    TEST_ASSERT_EQUAL_INT(3, clients);
    TEST_ASSERT_EQUAL_UINT32(1, from.pauses.size());
}

void test_the_idle_task_has_a_turn_every_second_while_a_connection_opens() {
    Storage from(100000);
    from.fault = [](std::size_t request, Storage::Fault &f) {
        if (request == 5) f.status = firmware::parts::NOT_CONNECTED;
    };
    String error;
    TEST_ASSERT_TRUE(install(from, error));
    TEST_ASSERT_EQUAL_INT(2, from.connections);
    TEST_ASSERT_EQUAL_UINT64(2 * 4200 * 1000, core.now);
    TEST_ASSERT_EQUAL_UINT64(1000 * 1000, core.withoutIdle);
}

void test_a_storage_that_falls_silent_ends_the_install_within_3_minutes() {
    // As long as a remote waits for the OSSM.
    Storage from(100000);
    from.fault = [&](std::size_t request, Storage::Fault &f) {
        if (request < 5) return;
        f.status = firmware::parts::NO_ANSWER;
        from.answerMs = 4200 + 15000;
    };
    const std::uint32_t started = from.now();
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_TRUE(from.now() - started < 3 * 60 * 1000);
}

void test_a_download_that_stays_incomplete_installs_nothing() {
    Storage from(100000);
    from.fault = [](std::size_t request, Storage::Fault &f) {
        if (request > 5) f.status = firmware::parts::NOT_CONNECTED;
    };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_EQUAL_INT(1, Update.aborted);
}

void test_a_refused_download_does_not_touch_the_flash() {
    Storage from(100000);
    from.fault = [](std::size_t, Storage::Fault &f) { f.status = 404; };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_TRUE(error.endsWith("(HTTP 404)"));
    TEST_ASSERT_EQUAL_INT(0, Update.begun);
    TEST_ASSERT_EQUAL_UINT32(1, from.asked.size());
}

void test_too_little_memory_says_so() {
    Storage from(100000);
    from.memory = 2500;
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_TRUE(error.startsWith("low-memory"));
}

void test_a_new_connection_needs_as_much_memory_as_the_first() {
    for (bool enough : {false, true}) {
        Storage from(100000);
        // What Update's buffer leaves of it.
        from.idle = 4096 + 28 * 1024 - (enough ? 0 : 1);
        from.fault = [](std::size_t request, Storage::Fault &f) {
            if (request == 5) f.breaks = 100;
        };
        String error;
        TEST_ASSERT_EQUAL(enough, install(from, error));
        TEST_ASSERT_EQUAL(enough, !error.startsWith("low-memory"));
        TEST_ASSERT_EQUAL_INT(enough ? 2 : 1, clients);
        TEST_ASSERT_EQUAL_INT(clients, from.connections);
        // It waits for the memory as long as for a network.
        TEST_ASSERT_EQUAL_UINT32(enough ? 1 : 5, from.pauses.size());
    }
}

void test_a_connection_that_the_server_closed_gives_its_memory_back_first() {
    Storage from(100000);
    from.fault = [](std::size_t request, Storage::Fault &f) {
        f.last = request == 5;
    };
    String error;
    TEST_ASSERT_TRUE(install(from, error));
    TEST_ASSERT_EQUAL_INT(2, clients);
    TEST_ASSERT_EQUAL_UINT32(0, from.pauses.size());
}

void test_a_memory_in_small_pieces_opens_no_connection() {
    Storage from(100000);
    from.fault = [](std::size_t request, Storage::Fault &f) {
        if (request != 5) return;
        largestIdle = 4095;
        f.breaks = 100;
    };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_TRUE(error.startsWith("low-memory"));
    TEST_ASSERT_EQUAL_INT(1, clients);
}

void test_a_flash_buffer_without_memory_says_so() {
    Storage from(100000);
    from.fault = [](std::size_t, Storage::Fault &) { Update.noBlock = true; };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_TRUE(error.startsWith("low-memory"));
    TEST_ASSERT_EQUAL_UINT32(1, from.asked.size());
    TEST_ASSERT_EQUAL_UINT32(0, Update.bytes.size());
}

// Each byte comes before the client gives up on it.
void test_single_bytes_do_not_hold_an_install_longer_than_15_minutes() {
    for (int status : {206, 200}) {
        Storage from(100000);
        from.memory = 20 * 1024;
        from.trickleMs = 14000;
        from.fault = [&](std::size_t, Storage::Fault &f) { f.status = status; };
        const std::uint32_t started = from.now();
        String error;
        TEST_ASSERT_FALSE(install(from, error));
        TEST_ASSERT_TRUE(error.startsWith("artifact download took too long"));
        TEST_ASSERT_TRUE(from.now() - started < 15 * 60 * 1000 + 15000);
        TEST_ASSERT_EQUAL_INT(1, clients);
    }
}

void test_a_slot_that_rejects_the_image_ends_the_download_at_once() {
    Storage from(100000);
    from.fault = [](std::size_t, Storage::Fault &) { Update.accepts = false; };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_EQUAL_STRING("update partition rejected artifact",
                             error.c_str());
    TEST_ASSERT_EQUAL_UINT32(1, from.asked.size());
}

// installSignedApplication, the only way into the installer: nothing but the
// one file the signature names is asked for.
void test_only_the_signed_file_is_asked_for() {
    Storage from(100000);
    const std::string signedSha256 = sha256Of(from.image);
    firmware::Decision offer;
    offer.artifactCount = 1;
    offer.artifacts[0].role = "application";
    offer.artifacts[0].url = "https://example.com/firmware.bin";
    offer.artifacts[0].sha256 = signedSha256;
    offer.artifacts[0].sizeBytes = from.image.size();

    const auto tries = [&](const firmware::Decision &decision,
                           const std::string &sha256) {
        storage = &from;
        from.asked.clear();
        Update = {};
        core = {};
        String error;
        const bool installed =
            firmware::installSignedApplication(decision, sha256, error);
        TEST_ASSERT_EQUAL(installed, error.isEmpty());
        TEST_ASSERT_EQUAL(installed, Update.finished == 1);
        // Refused before the first request, so before the flash as well.
        if (!installed) {
            TEST_ASSERT_EQUAL_UINT32(0, from.asked.size());
            TEST_ASSERT_EQUAL_INT(0, Update.begun);
        }
        return installed;
    };

    TEST_ASSERT_TRUE(tries(offer, signedSha256));
    TEST_ASSERT_TRUE(Update.bytes == from.image);

    TEST_ASSERT_FALSE(tries(offer, ""));
    TEST_ASSERT_FALSE(tries(offer, std::string(64, 'a')));
    TEST_ASSERT_FALSE(tries({}, signedSha256));

    firmware::Decision other = offer;
    other.artifacts[1] = offer.artifacts[0];
    other.artifacts[1].role = "filesystem";
    other.artifactCount = 2;
    TEST_ASSERT_FALSE(tries(other, signedSha256));
    other.artifacts[1].role = "application";
    TEST_ASSERT_FALSE(tries(other, signedSha256));
    other.artifacts[0].role = "filesystem";
    other.artifactCount = 1;
    TEST_ASSERT_FALSE(tries(other, signedSha256));
}

// The running version says that it works before the OSSM can start from the new
// one, and only when that one is whole.
void test_the_running_version_has_its_word_right_before_the_switch() {
    static int asked;
    enum { Right, Broken, Shorter, NoSwitch };
    for (const int now : {Right, Broken, Shorter, NoSwitch}) {
        Storage from(100000);
        firmware::Decision offer;
        offer.artifactCount = 1;
        offer.artifacts[0].role = "application";
        offer.artifacts[0].url = "https://example.com/firmware.bin";
        offer.artifacts[0].sha256 = sha256Of(from.image);
        offer.artifacts[0].sizeBytes = from.image.size();
        if (now == Broken) from.image[70000] ^= 1;
        storage = &from;
        Update = {};
        core = {};
        if (now == Shorter)
            from.fault = [](std::size_t, Storage::Fault &) { Update.takes = 50000; };
        if (now == NoSwitch) Update.ends = false;
        asked = 0;
        String error;
        const bool installed = firmware::installSignedApplication(
            offer, offer.artifacts[0].sha256, error, [] {
                ++asked;
                TEST_ASSERT_EQUAL_UINT32(100000, Update.bytes.size());
                TEST_ASSERT_EQUAL_INT(0, Update.finished);
            });
        TEST_ASSERT_EQUAL(now == Right, installed);
        TEST_ASSERT_EQUAL_INT(now == Right || now == NoSwitch ? 1 : 0, asked);
    }
}

// Another offer that arrives during the download changes nothing: the image
// has to be the one whose signature was checked.
void test_an_offer_that_changes_during_the_download_installs_nothing_else() {
    for (const bool imageToo : {false, true}) {
        Storage from(100000);
        const std::vector<unsigned char> signedImage = from.image;
        std::string signedSha256 = sha256Of(signedImage);
        firmware::Decision offer;
        offer.artifactCount = 1;
        offer.artifacts[0].role = "application";
        offer.artifacts[0].url = "https://example.com/firmware.bin";
        offer.artifacts[0].sha256 = signedSha256;
        offer.artifacts[0].sizeBytes = from.image.size();
        from.fault = [&](std::size_t request, Storage::Fault &) {
            if (request != 5) return;
            std::vector<unsigned char> other = signedImage;
            other[99999] ^= 1;
            offer.artifacts[0].sha256 = sha256Of(other);
            signedSha256 = offer.artifacts[0].sha256;
            if (imageToo) from.image = other;
        };
        storage = &from;
        Update = {};
        core = {};
        String error;
        const bool installed =
            firmware::installSignedApplication(offer, signedSha256, error);
        TEST_ASSERT_EQUAL(!imageToo, installed);
        TEST_ASSERT_EQUAL_INT(installed ? 1 : 0, Update.finished);
        if (installed) {
            TEST_ASSERT_TRUE(Update.bytes == signedImage);
        } else {
            TEST_ASSERT_EQUAL_STRING("artifact SHA-256 mismatch",
                                     error.c_str());
        }
    }
}

void test_a_failed_write_installs_nothing() {
    Storage from(100000);
    from.fault = [](std::size_t, Storage::Fault &) { Update.takes = 50000; };
    String error;
    TEST_ASSERT_FALSE(install(from, error));
    TEST_ASSERT_EQUAL_STRING("artifact write failed", error.c_str());
    TEST_ASSERT_EQUAL_INT(1, Update.aborted);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_checksum_is_the_real_one);
    RUN_TEST(test_a_release_is_installed_with_6_kb_in_one_block);
    RUN_TEST(test_a_wrong_checksum_installs_nothing);
    RUN_TEST(test_a_broken_connection_is_replaced_by_a_new_one);
    RUN_TEST(
        test_the_idle_task_has_a_turn_every_second_while_a_connection_opens);
    RUN_TEST(test_a_storage_that_falls_silent_ends_the_install_within_3_minutes);
    RUN_TEST(test_a_download_that_stays_incomplete_installs_nothing);
    RUN_TEST(test_a_refused_download_does_not_touch_the_flash);
    RUN_TEST(test_too_little_memory_says_so);
    RUN_TEST(test_a_new_connection_needs_as_much_memory_as_the_first);
    RUN_TEST(
        test_a_connection_that_the_server_closed_gives_its_memory_back_first);
    RUN_TEST(test_a_memory_in_small_pieces_opens_no_connection);
    RUN_TEST(test_a_flash_buffer_without_memory_says_so);
    RUN_TEST(test_single_bytes_do_not_hold_an_install_longer_than_15_minutes);
    RUN_TEST(test_a_slot_that_rejects_the_image_ends_the_download_at_once);
    RUN_TEST(test_a_failed_write_installs_nothing);
    RUN_TEST(test_only_the_signed_file_is_asked_for);
    RUN_TEST(test_the_running_version_has_its_word_right_before_the_switch);
    RUN_TEST(
        test_an_offer_that_changes_during_the_download_installs_nothing_else);
    return UNITY_END();
}
