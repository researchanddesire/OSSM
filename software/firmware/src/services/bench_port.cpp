#include "bench_port.h"

#include <Arduino.h>
#include <cstring>
#include <esp_heap_caps.h>
#include <lwip/tcpip.h>
#include <lwip/udp.h>

#if __has_include("utils/alloc_watch.h")
#include "utils/alloc_watch.h"
static uint32_t failedRequests() { return failedAllocations(); }
static void watchRequests() {}
#else
static volatile uint32_t failedCount;
static void IRAM_ATTR onFailed(size_t, uint32_t, const char *) { failedCount = failedCount + 1; }
static uint32_t failedRequests() { return failedCount; }
static void watchRequests() { heap_caps_register_failed_alloc_callback(onFailed); }
#endif

namespace {
constexpr uint16_t kPort = 40123;  // closed on every OSSM
udp_pcb *taker = nullptr;
volatile uint32_t taken;

void take(void *, udp_pcb *, pbuf *packet, const ip_addr_t *, u16_t) {
    pbuf_free(packet);
    taken = taken + 1;
}
void openPort(void *) {
    if (taker == nullptr && (taker = udp_new()) != nullptr) {
        udp_bind(taker, IP_ADDR_ANY, kPort);
        udp_recv(taker, take, nullptr);
    }
}
void closePort(void *) {
    if (taker != nullptr) udp_remove(taker);
    taker = nullptr;
}
}  // namespace

bool benchPortCommand(const char *command) {
    if (strncmp(command, "benchport", 9) != 0) return false;
    bool given = true;
    if (strcmp(command, "benchport on") == 0) {
        watchRequests();
        given = tcpip_callback(openPort, nullptr) == ERR_OK;
        vTaskDelay(pdMS_TO_TICKS(20));
    } else if (strcmp(command, "benchport off") == 0) {
        given = tcpip_callback(closePort, nullptr) == ERR_OK;
        vTaskDelay(pdMS_TO_TICKS(20));
    } else if (command[9] != '\0') return false;
    constexpr uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    Serial.printf("\nRAD_BENCH_PORT {\"given\":%d,\"open\":%d,\"taken\":%lu,\"failed\":%lu,\"free\":%u,\"largest\":%u,\"least\":%u,\"uptime_ms\":%lu}\n",
                  given, taker != nullptr, static_cast<unsigned long>(taken), static_cast<unsigned long>(failedRequests()),
                  static_cast<unsigned>(heap_caps_get_free_size(internal)), static_cast<unsigned>(heap_caps_get_largest_free_block(internal)),
                  static_cast<unsigned>(heap_caps_get_minimum_free_size(internal)), static_cast<unsigned long>(millis()));
    return true;
}
