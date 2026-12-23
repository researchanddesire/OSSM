#include "bench2393.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <lwip/sockets.h>
#include <mbedtls/base64.h>
#include <nvs.h>
#include <esp_rom_crc.h>

#include <cstring>
#include <memory>
#include <mutex>
#include <new>

#include "services/motorSafety.h"
#include "services/serialIdentityProtocol.h"

namespace {
enum class Rule : uint8_t { Allow, RefuseSubscribe, CutSubscribe, CutPublish };
volatile Rule rule = Rule::Allow;
volatile int peer = -1;
std::mutex sendLock;
uint8_t packet[1200];  // the server task's
uint8_t message[2600];  // the console's
size_t messageLength = 0;
uint16_t nextId = 0x2300;

bool sendAll(const uint8_t *data, size_t length) {
    std::lock_guard<std::mutex> lock(sendLock);
    const int to = peer;
    if (to < 0) return false;
    while (length) {
        const int sent = send(to, data, length, 0);
        if (sent <= 0) return false;
        data += sent;
        length -= size_t(sent);
    }
    return true;
}

bool readAll(int from, uint8_t *data, size_t length) {
    while (length) {
        const int got = recv(from, data, length, 0);
        if (got <= 0) return false;
        data += got;
        length -= size_t(got);
    }
    return true;
}

bool isPatternTopic(const char *topic, size_t length) {
    static constexpr char part[] = "/patterns";
    for (size_t i = 0; i + sizeof(part) - 1 <= length; ++i)
        if (memcmp(topic + i, part, sizeof(part) - 1) == 0) return true;
    return false;
}

bool onPublish(uint8_t first, size_t length) {
    if (length < 2) return false;
    const size_t topicLength = size_t(packet[0]) << 8 | packet[1];
    const uint8_t qos = first >> 1 & 3;
    size_t at = 2 + topicLength;
    if (at + (qos ? 2 : 0) > length) return false;
    const uint8_t id[2] = {packet[at], packet[at + 1]};
    if (qos) at += 2;
    const char *topic = reinterpret_cast<const char *>(packet) + 2;
    if (isPatternTopic(topic, topicLength)) {
        Serial.printf("RAD_BENCH_MQTT %.*s %.*s\n", int(topicLength), topic, int(length - at),
                      reinterpret_cast<const char *>(packet) + at);
        if (rule == Rule::CutPublish) return false;
    }
    if (!qos) return true;
    const uint8_t answer[4] = {uint8_t(qos == 1 ? 0x40 : 0x50), 2, id[0], id[1]};
    return sendAll(answer, sizeof(answer));
}

bool onSubscribe(size_t length) {
    if (length < 6) return false;
    const size_t topicLength = size_t(packet[2]) << 8 | packet[3];
    Serial.printf("RAD_BENCH_SUBSCRIBE %.*s\n", int(topicLength), reinterpret_cast<const char *>(packet) + 4);
    if (rule == Rule::CutSubscribe) return false;
    const uint8_t granted = rule == Rule::RefuseSubscribe ? 0x80 : 1;
    const uint8_t answer[5] = {0x90, 3, packet[0], packet[1], granted};
    return sendAll(answer, sizeof(answer));
}

bool onePacket(int from) {
    uint8_t first;
    if (!readAll(from, &first, 1)) return false;
    size_t length = 0;
    for (int shift = 0;; shift += 7) {
        uint8_t part;
        if (shift > 21 || !readAll(from, &part, 1)) return false;
        length |= size_t(part & 127) << shift;
        if (!(part & 128)) break;
    }
    // What does not fit is of no interest: only its start is kept.
    const size_t kept = min(length, sizeof(packet));
    if (!readAll(from, packet, kept)) return false;
    for (size_t left = length - kept; left;) {
        uint8_t rest[64];
        const size_t part = min(left, sizeof(rest));
        if (!readAll(from, rest, part)) return false;
        left -= part;
    }
    switch (first >> 4) {
        case 1: {
            static constexpr uint8_t welcome[] = {0x20, 2, 0, 0};
            Serial.print("RAD_BENCH_SESSION begins\n");
            return sendAll(welcome, sizeof(welcome));
        }
        case 3: return onPublish(first, kept);
        case 4: Serial.print("RAD_BENCH_TAKEN\n"); return true;
        case 6: {
            const uint8_t answer[4] = {0x70, 2, packet[0], packet[1]};
            return sendAll(answer, sizeof(answer));
        }
        case 8: return onSubscribe(kept);
        case 12: {
            static constexpr uint8_t pong[] = {0xd0, 0};
            return sendAll(pong, sizeof(pong));
        }
        case 14: return false;
        default: return true;
    }
}

void serve(void *) {
    const int listener = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    sockaddr_in at{};
    at.sin_family = AF_INET;
    at.sin_port = htons(bench2393::port);
    at.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (listener < 0 || bind(listener, reinterpret_cast<sockaddr *>(&at), sizeof(at)) != 0 || listen(listener, 1) != 0) {
        Serial.printf("RAD_BENCH_SESSION no server: %d\n", errno);
        vTaskDelete(nullptr);
    }
    for (;;) {
        const int client = accept(listener, nullptr, nullptr);
        if (client < 0) {
            delay(200);
            continue;
        }
        peer = client;
        while (onePacket(client)) {}
        {
            std::lock_guard<std::mutex> lock(sendLock);
            peer = -1;
        }
        close(client);
        Serial.print("RAD_BENCH_SESSION ends\n");
    }
}

// Puts the message together with what comes before it on the wire, and sends its
// first `bytes`.
bool deliver(uint32_t slot, size_t bytes) {
    char topic[96];
    const int topicLength = snprintf(topic, sizeof(topic), "ossm/%s/patterns/%lu", bench2393::login,
                                     static_cast<unsigned long>(slot));
    uint8_t head[8 + sizeof(topic)];
    size_t at = 0;
    head[at++] = 0x32;
    for (size_t left = 2 + topicLength + 2 + messageLength; left; left >>= 7)
        head[at++] = uint8_t(left & 127) | (left > 127 ? 128 : 0);
    head[at++] = uint8_t(topicLength >> 8);
    head[at++] = uint8_t(topicLength);
    memcpy(head + at, topic, size_t(topicLength));
    at += size_t(topicLength);
    ++nextId;
    head[at++] = uint8_t(nextId >> 8);
    head[at++] = uint8_t(nextId);
    return sendAll(head, at) && sendAll(message, bytes);
}

bool cut() {
    const int client = peer;
    if (client >= 0) shutdown(client, SHUT_RDWR);
    return client >= 0;
}

void memory(const char *when) {
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    Serial.printf("RAD_BENCH_MEMORY {\"when\":\"%s\",\"free\":%u,\"largest\":%u,\"lowest\":%u}\n", when,
                  unsigned(heap_caps_get_free_size(internal)), unsigned(heap_caps_get_largest_free_block(internal)),
                  unsigned(heap_caps_get_minimum_free_size(internal)));
}

// What the OSSM keeps about its patterns: names of the entries, sizes and
// checksums, never the content. Read before and after the test and compared.
constexpr char patternStorage[] = "drawnPattern";

void listStorage() {
    unsigned count = 0;
    nvs_handle_t handle;
    if (nvs_open(patternStorage, NVS_READONLY, &handle) != ESP_OK) {
        Serial.print("RAD_BENCH_STORAGE none\n");
        return;
    }
    for (auto it = nvs_entry_find("nvs", patternStorage, NVS_TYPE_ANY); it; it = nvs_entry_next(it), ++count) {
        nvs_entry_info_t entry;
        nvs_entry_info(it, &entry);
        size_t size = 0;
        uint32_t sum = 0;
        if (entry.type == NVS_TYPE_BLOB && nvs_get_blob(handle, entry.key, nullptr, &size) == ESP_OK) {
            std::unique_ptr<uint8_t[]> data(new (std::nothrow) uint8_t[size]);
            if (data && nvs_get_blob(handle, entry.key, data.get(), &size) == ESP_OK) sum = esp_rom_crc32_le(0, data.get(), size);
        }
        Serial.printf("RAD_BENCH_STORAGE %s type %u size %u crc %08lx\n", entry.key, unsigned(entry.type), unsigned(size),
                      static_cast<unsigned long>(sum));
    }
    nvs_close(handle);
    Serial.printf("RAD_BENCH_STORAGE entries %u\n", count);
}

// Takes one slot and every note about dashboard versions out again. For a slot
// that was empty before the test.
bool forget(uint32_t slot) {
    if (slot > 3) return false;
    return runStoppedMotorStorage([&] {
        nvs_handle_t handle;
        if (nvs_open(patternStorage, NVS_READWRITE, &handle) != ESP_OK) return false;
        char key[16];
        snprintf(key, sizeof(key), "slot4_%lu", static_cast<unsigned long>(slot));
        nvs_erase_key(handle, key);
        for (unsigned i = 0; i < 4; ++i) {
            snprintf(key, sizeof(key), "link%u", i);
            nvs_erase_key(handle, key);
        }
        const bool done = nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
        return done;
    });
}
}  // namespace

namespace bench2393 {
void begin() {
    static bool begun = false;
    if (begun) return;
    begun = true;
    xTaskCreatePinnedToCore(serve, "benchServer", 3584, nullptr, 2, nullptr, 0);
}

bool command(const char *command) {
    static constexpr char put[] = "benchput ";
    uint32_t value = 0;
    if (strncmp(command, put, sizeof(put) - 1) == 0) {
        const char *text = command + sizeof(put) - 1;
        size_t added = 0;
        const int bad = mbedtls_base64_decode(message + messageLength, sizeof(message) - messageLength, &added,
                                              reinterpret_cast<const uint8_t *>(text), strlen(text));
        if (!bad) messageLength += added;
        Serial.printf("RAD_BENCH_PUT %s %u\n", bad ? "bad" : "ok", unsigned(messageLength));
    } else if (strcmp(command, "benchclear") == 0) {
        messageLength = 0;
        Serial.print("RAD_BENCH_PUT ok 0\n");
    } else if (serialIdentity::unsignedArgument(command, "benchsend", value)) {
        const bool sent = deliver(value, messageLength);
        Serial.printf("RAD_BENCH_SENT %s %u\n", sent ? "ok" : "failed", unsigned(messageLength));
    } else if (serialIdentity::unsignedArgument(command, "benchrule", value) && value <= 3) {
        rule = Rule(value);
        Serial.printf("RAD_BENCH_RULE %lu\n", static_cast<unsigned long>(value));
    } else if (strcmp(command, "benchcut") == 0) {
        Serial.printf("RAD_BENCH_CUT %s\n", cut() ? "ok" : "no session");
    } else if (serialIdentity::unsignedArgument(command, "benchhalf", value)) {
        // The line drops in the middle of a message.
        const bool sent = deliver(value, messageLength / 2);
        delay(200);
        Serial.printf("RAD_BENCH_HALF %s %u\n", cut() && sent ? "ok" : "failed", unsigned(messageLength / 2));
    } else if (serialIdentity::unsignedArgument(command, "benchhold", value) && value <= 60000) {
        // Takes this much memory away, so that a pattern arrives without room for it.
        static void *held = nullptr;
        heap_caps_free(held);
        held = value ? heap_caps_malloc(value, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) : nullptr;
        Serial.printf("RAD_BENCH_HOLD %s %lu\n", !value || held ? "ok" : "failed", static_cast<unsigned long>(value));
        memory("held");
    } else if (strcmp(command, "benchmemory") == 0) {
        memory("now");
    } else if (strcmp(command, "benchstorage") == 0) {
        listStorage();
    } else if (serialIdentity::unsignedArgument(command, "benchforget", value)) {
        Serial.printf("RAD_BENCH_FORGET %s\n", forget(value) ? "ok" : "failed");
    } else {
        return false;
    }
    return true;
}
}  // namespace bench2393
