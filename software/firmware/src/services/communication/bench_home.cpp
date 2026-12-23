#include "bench_home.h"

#include <Arduino.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <esp_freertos_hooks.h>
#include <esp_timer.h>
#include "nimble/nimble/include/nimble/nimble_npl.h"
#include "nimble/porting/nimble/include/nimble/nimble_port.h"

namespace {
constexpr uint32_t hostEveryUs = 5000;

uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }

// How long somebody went without a turn at most.
struct Turns {
    std::atomic<uint32_t> last{0}, longest{0};
    void begin() { last = now(); longest = 0; }
    void had() {
        const uint32_t at = now(), gap = at - last.exchange(at);
        if (gap > longest.load(std::memory_order_relaxed)) longest = gap;
    }
    uint32_t most() const { return max(longest.load(), now() - last.load()); }
};

std::atomic<bool> watching{false};
Turns idle, host;
ble_npl_event hostEvent;
esp_timer_handle_t hostTimer = nullptr;

struct Seek { uint32_t us, idleUs, ownUs, idleGapUs, hostGapUs; } seek{};
uint32_t beganUs, idleRan, ownRan;

uint32_t ran(TaskHandle_t task) {
    TaskStatus_t info;
    vTaskGetInfo(task, &info, pdFALSE, eReady);
    return info.ulRunTimeCounter;
}
bool idleTurn() {
    if (watching.load(std::memory_order_relaxed)) idle.had();
    return true;
}
void hostTurn(ble_npl_event *) {
    if (watching.load(std::memory_order_relaxed)) host.had();
}
void askHost(void *) {
    static bool ready = false;
    if (!ready) {
        // The first home can begin before Bluetooth is up.
        if (!NimBLEDevice::isInitialized()) return;
        ble_npl_event_init(&hostEvent, hostTurn, nullptr);
        ready = true;
    }
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &hostEvent);
}
}  // namespace

void benchHomeBegan() {
    if (hostTimer == nullptr) {
        esp_register_freertos_idle_hook_for_cpu(idleTurn, 0);
        esp_timer_create_args_t args = {};
        args.callback = askHost;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "benchHome";
        if (esp_timer_create(&args, &hostTimer) != ESP_OK) hostTimer = nullptr;
    }
    if (hostTimer != nullptr && !watching.load()) esp_timer_start_periodic(hostTimer, hostEveryUs);
    idle.begin();
    host.begin();
    idleRan = ran(xTaskGetIdleTaskHandleForCPU(0));
    ownRan = ran(xTaskGetCurrentTaskHandle());
    beganUs = now();
    watching = true;
}

void benchHomeSeen() {
    if (!watching.exchange(false)) return;
    seek = {now() - beganUs, ran(xTaskGetIdleTaskHandleForCPU(0)) - idleRan,
            ran(xTaskGetCurrentTaskHandle()) - ownRan, idle.most(), host.most()};
    if (hostTimer != nullptr) esp_timer_stop(hostTimer);
}

void benchHomeShow(int pass) {
    if (seek.us == 0) return;
    const auto percent = [](uint32_t part) { return 100.0f * static_cast<float>(part) / static_cast<float>(seek.us); };
    Serial.printf("\nRAD_BENCH_SEEK {\"pass\":%d,\"ms\":%lu,\"idle_percent\":%.1f,\"homing_percent\":%.1f,"
                  "\"idle_waits_ms\":%.1f,\"bluetooth_waits_ms\":%.1f}\n",
                  pass, static_cast<unsigned long>(seek.us / 1000), percent(seek.idleUs), percent(seek.ownUs),
                  seek.idleGapUs / 1000.0f, seek.hostGapUs / 1000.0f);
    seek = {};
}
