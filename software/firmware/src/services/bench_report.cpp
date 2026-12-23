#include "bench_report.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <lwip/sockets.h>
#include <sys/queue.h>

#include <atomic>
#include <cstring>

#include "ossm/pages/pairing.h"
#include "ossm/session_reporter.h"
#include "services/serialIdentityProtocol.h"

// The lists behind heap_caps_get_minimum_free_size() (heap_private.h and
// multi_heap.c of the installed framework), to start its record again.
extern "C" {
struct bench_heap_record {
    void *lock;
    size_t freeBytes;
    size_t lowestFreeBytes;
};
struct bench_heap {
    uint32_t caps[3];
    intptr_t start, end;
    portMUX_TYPE mux;
    bench_heap_record *heap;
    SLIST_ENTRY(bench_heap) next;
};
extern SLIST_HEAD(bench_heaps, bench_heap) registered_heaps;

int __real_lwip_socket(int domain, int type, int protocol);
int __real_lwip_connect(int s, const struct sockaddr *name, socklen_t length);
int __wrap_lwip_socket(int domain, int type, int protocol);
int __wrap_lwip_connect(int s, const struct sockaddr *name, socklen_t length);
}

namespace {
constexpr uint32_t kInternal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

int listener = -1, given = -1;

bool listening() {
    if (listener >= 0) return true;
    const int made = __real_lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    sockaddr_in at{};
    at.sin_family = AF_INET;
    at.sin_port = htons(bench_report::port);
    at.sin_addr.s_addr = htonl(INADDR_ANY);
    if (made >= 0 && bind(made, reinterpret_cast<sockaddr *>(&at), sizeof(at)) == 0 && listen(made, 1) == 0) {
        listener = made;
        return true;
    }
    if (made >= 0) close(made);
    return false;
}

enum What : uint8_t { Speed, Stop, kinds };
constexpr const char *names[kinds] = {"speed", "stop"};
constexpr size_t kMost = 256;
constexpr uint32_t kUnitUs = 4;
uint16_t took[kinds][kMost];
std::atomic<uint16_t> counted[kinds];
volatile uint32_t cameUs[kinds];
volatile bool waiting[kinds];

void took_effect(What what) {
    if (!waiting[what]) return;
    waiting[what] = false;
    const uint32_t us = micros() - cameUs[what];
    const size_t place = counted[what].load();
    if (place >= kMost) return;
    took[what][place] = min<uint32_t>(us / kUnitUs, 65535);
    counted[what] = place + 1;
}

void tellTook() {
    for (size_t what = 0; what < kinds; ++what) {
        const size_t all = counted[what].load();
        for (size_t at = 0; at < all; at += 24) {
            Serial.printf("RAD_BENCH_TOOK {\"what\":\"%s\",\"from\":%u,\"of\":%u,\"us\":[", names[what], unsigned(at), unsigned(all));
            for (size_t i = at; i < min<size_t>(all, at + 24); ++i)
                Serial.printf("%s%lu", i > at ? "," : "", static_cast<unsigned long>(took[what][i]) * kUnitUs);
            Serial.print("]}\n");
        }
        counted[what] = 0;
    }
    Serial.print("RAD_BENCH_TOOK over\n");
}

void memory(bool again) {
    Serial.printf("RAD_BENCH_MEMORY {\"free\":%u,\"largest\":%u,\"lowest\":%u,\"again\":%s}\n",
                  unsigned(heap_caps_get_free_size(kInternal)), unsigned(heap_caps_get_largest_free_block(kInternal)),
                  unsigned(heap_caps_get_minimum_free_size(kInternal)), again ? "true" : "false");
    if (!again) return;
    bench_heap *heap;
    SLIST_FOREACH(heap, &registered_heaps, next) {
        if (heap->heap != nullptr) heap->heap->lowestFreeBytes = heap->heap->freeBytes;
    }
}
}  // namespace

// The client's own call for a connection ends in one the PC has opened. The
// addresses are swapped, and everything after it is the real thing.
int __wrap_lwip_socket(int domain, int type, int protocol) {
    if (type != SOCK_STREAM || strcmp(pcTaskGetName(nullptr), "mqtt_task") != 0)
        return __real_lwip_socket(domain, type, protocol);
    if (!listening()) return -1;
    const uint32_t since = millis();
    while (millis() - since < 8000) {
        fd_set ready;
        FD_ZERO(&ready);
        FD_SET(listener, &ready);
        timeval limit{1, 0};
        if (select(listener + 1, &ready, nullptr, nullptr, &limit) <= 0) continue;
        const int came = accept(listener, nullptr, nullptr);
        if (came < 0) continue;
        // The PC may have given up on this one while the client waited.
        uint8_t first;
        if (recv(came, &first, 1, MSG_PEEK | MSG_DONTWAIT) == 0) {
            close(came);
            continue;
        }
        given = came;
        return came;
    }
    errno = ETIMEDOUT;
    return -1;
}

int __wrap_lwip_connect(int s, const struct sockaddr *name, socklen_t length) {
    if (s < 0 || s != given) return __real_lwip_connect(s, name, length);
    given = -1;
    return 0;
}

namespace bench_report {
volatile bool oldLoop = false, oldReports = false, paired = false;

const char rootCa[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIDlDCCAnygAwIBAgIUNJkx6iGnOCDhPa51Q/uq/XkwBUowDQYJKoZIhvcNAQEL\n"
    "BQAwYjELMAkGA1UEBhMCVVMxEzARBgNVBAoMCkJlbmNoIE9ubHkxGjAYBgNVBAsM\n"
    "EXd3dy5iZW5jaC5pbnZhbGlkMSIwIAYDVQQDDBlCZW5jaCBPbmx5IEdsb2JhbCBS\n"
    "b290IEcyMB4XDTI2MTIyMzEyNTIzNVoXDTQ2MTIxODEyNTIzNVowYjELMAkGA1UE\n"
    "BhMCVVMxEzARBgNVBAoMCkJlbmNoIE9ubHkxGjAYBgNVBAsMEXd3dy5iZW5jaC5p\n"
    "bnZhbGlkMSIwIAYDVQQDDBlCZW5jaCBPbmx5IEdsb2JhbCBSb290IEcyMIIBIjAN\n"
    "BgkqhkiG9w0BAQEFAAOCAQ8AMIIBCgKCAQEAl7M8p9rgRa81IvaGRtVN6TgjSeQi\n"
    "1R1Fg07xQswGuvoxEglO5Uu2AAYLyTe2+84CpCQkyE7KQiw77NQandkZexLfqgRl\n"
    "38X1I+HhCLOgKeiCDJUuAbsfQ5W+M5tX3QXFL0oBwpsaAAbiiK2Mh+0yUEZkQabQ\n"
    "Knp82vB8DGCuPj0bLOG8YkB6k/uxV3qkrzSuRuO/eAAdfP5GG6sg7HU53eo4NTJ4\n"
    "Ju30mKtRQ/zoFOxCI2+SKHKjllClQ+k2U5+rJTq+aXYxtp8FiN1EGJ0AIujfNFIm\n"
    "bWxIsxCPV2dJH8Jr2vQWzYXKCDDwLmQtCKQVUiWLaZzR4N+F/rS2C/BGCQIDAQAB\n"
    "o0IwQDAPBgNVHRMBAf8EBTADAQH/MA4GA1UdDwEB/wQEAwIBhjAdBgNVHQ4EFgQU\n"
    "RmTicohqnfpHD5pKGAqfZgnCSs0wDQYJKoZIhvcNAQELBQADggEBAAJr5ksn0spU\n"
    "yauZxIJd97JS1PQAVcEvqtjbsbZ4yCfIaVN/HfG9bJ4+zTKtBM2+C4ijpEuLiv7L\n"
    "AOrLYsRfRy1Z2DUZ6l8ezvYq77fgd0miAJz0hHIHKSXeWtvC+yxHZswe8s2z+ScB\n"
    "7J8mARdLVcYwp+eWyTVb7RR3OndCKmPX3VxRDtZgLNVS3jV87akAZHaeI5IJZETS\n"
    "5ooAMy1hKv/48iNNHeG6YkiXQQsOQ/Xgri/W4djGbpdP+G0Zj/bPBPqm/5UMeKub\n"
    "ITwxKyvMLBei3F0++ctcCWKnhJVWMmces45UV6F+zrIwfPKj9dxBjFAkX8HR5cyy\n"
    "ucj/cWis9yU=\n"
    "-----END CERTIFICATE-----\n";

void commandCame(const char *command) {
    const bool stop = strcmp(command, "go:menu") == 0;
    if (!stop && strncmp(command, "set:speed:", 10) != 0) return;
    const What what = stop ? Stop : Speed;
    cameUs[what] = micros();
    waiting[what] = true;
}
void speedWritten() { took_effect(Speed); }
void stopInHand() { took_effect(Stop); }

bool command(const char *line) {
    uint32_t n = 0;
    if (strcmp(line, "benchloop old") == 0) oldLoop = true;
    else if (strcmp(line, "benchloop new") == 0) oldLoop = false;
    else if (strcmp(line, "benchreport old") == 0) oldReports = true;
    else if (strcmp(line, "benchreport new") == 0) oldReports = false;
    else if (strcmp(line, "benchpaired on") == 0) paired = true;
    else if (strcmp(line, "benchpaired off") == 0) paired = false;
    else if (serialIdentity::unsignedArgument(line, "benchseconds", n)) session_reporter::setSeconds(n);
    else if (strcmp(line, "benchtook") == 0) { tellTook(); return true; }
    else if (strcmp(line, "benchmemory") == 0) { memory(false); return true; }
    else if (strcmp(line, "benchlow") == 0) { memory(true); return true; }
    else if (strcmp(line, "benchcheck") == 0) { pages::benchPairingRound(); return true; }
    else if (strcmp(line, "benchip") == 0) {
        Serial.printf("RAD_BENCH_IP %s\n", WiFi.localIP().toString().c_str());
        return true;
    } else return false;
    Serial.printf("RAD_BENCH_FORM loop=%s report=%s paired=%s\n", oldLoop ? "old" : "new", oldReports ? "old" : "new",
                  paired ? "on" : "off");
    return true;
}
}  // namespace bench_report
