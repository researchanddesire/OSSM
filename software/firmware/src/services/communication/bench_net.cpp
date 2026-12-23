#include "bench_net.h"

#include <Arduino.h>
#include <atomic>
#include <cstring>
#include <memory>
#include <new>
#include <esp_freertos_hooks.h>
#include <esp_timer.h>
#include "mqtt.h"
#include "nimble/nimble/include/nimble/nimble_npl.h"
#include "nimble/porting/nimble/include/nimble/nimble_port.h"

// What each core runs at this moment (freertos/tasks.c).
extern "C" void *volatile pxCurrentTCB[];

namespace {
constexpr size_t kWho = static_cast<size_t>(BenchNet::Count);
constexpr uint32_t kHostEveryUs = 5000;
constexpr UBaseType_t kLentPriority = 23;

std::atomic<bool> watching{false};
std::atomic<uint32_t> last[kWho], longest[kWho];
std::atomic<uint32_t> beganMs{0};
std::atomic<int> lentAtMs{-1}, lentForMs{-1}, lentCore{-1};
std::atomic<bool> lendWanted{false};
std::atomic<bool> connecting{false};
std::atomic<uint32_t> attempts{0}, ended{0};
// Counted by the tick interrupt of each core: milliseconds that the client's
// task ran there, how long it has been running now, and its longest run.
std::atomic<uint32_t> ranMs[2], streakMs[2], longestRunMs[2];
std::atomic<TaskHandle_t> clientTask{nullptr};
std::atomic<bool> running{false};
ble_npl_event hostEvent;
esp_timer_handle_t hostTimer = nullptr;

uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }

void IRAM_ATTR tick(int core) {
    if (pxCurrentTCB[core] != clientTask.load(std::memory_order_relaxed)) {
        streakMs[core].store(0, std::memory_order_relaxed);
        return;
    }
    ranMs[core].store(ranMs[core].load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
    const uint32_t streak = streakMs[core].load(std::memory_order_relaxed) + 1;
    streakMs[core].store(streak, std::memory_order_relaxed);
    if (streak > longestRunMs[core].load(std::memory_order_relaxed))
        longestRunMs[core].store(streak, std::memory_order_relaxed);
}
void IRAM_ATTR tick0() { tick(0); }
void IRAM_ATTR tick1() { tick(1); }

bool idle0() { benchNetMark(BenchNet::Idle0); return true; }
bool idle1() { benchNetMark(BenchNet::Idle1); return true; }
void hostRan(ble_npl_event *) { benchNetMark(BenchNet::Host); }
void askHost(void *) { ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &hostEvent); }

void startWatching() {
    for (size_t who = 0; who < kWho; ++who) {
        last[who] = now();
        longest[who] = 0;
    }
    lentAtMs = lentForMs = lentCore = -1;
    for (int core = 0; core < 2; ++core) ranMs[core] = streakMs[core] = longestRunMs[core] = 0;
    watching = true;
    esp_register_freertos_tick_hook_for_cpu(tick0, 0);
    esp_register_freertos_tick_hook_for_cpu(tick1, 1);
    esp_register_freertos_idle_hook_for_cpu(idle0, 0);
    esp_register_freertos_idle_hook_for_cpu(idle1, 1);
    if (hostTimer == nullptr) {
        ble_npl_event_init(&hostEvent, hostRan, nullptr);
        esp_timer_create_args_t args = {};
        args.callback = askHost;
        args.dispatch_method = ESP_TIMER_TASK;
        args.name = "benchHost";
        esp_timer_create(&args, &hostTimer);
    }
    if (hostTimer != nullptr) esp_timer_start_periodic(hostTimer, kHostEveryUs);
}

unsigned long most(BenchNet who) {
    // A gap that is still open counts as well.
    const size_t index = static_cast<size_t>(who);
    const uint32_t open = now() - last[index].load();
    const uint32_t closed = longest[index].load();
    return open > closed ? open : closed;
}

void stopWatching(const char *how) {
    if (!watching.exchange(false)) return;
    if (hostTimer != nullptr) esp_timer_stop(hostTimer);
    esp_deregister_freertos_tick_hook_for_cpu(tick0, 0);
    esp_deregister_freertos_tick_hook_for_cpu(tick1, 1);
    esp_deregister_freertos_idle_hook_for_cpu(idle0, 0);
    esp_deregister_freertos_idle_hook_for_cpu(idle1, 1);
    // From the client's own task. Its handle is spelled out: without one,
    // these two answer for whatever runs on core 0.
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    constexpr size_t kLine = 480;
    std::unique_ptr<char[]> line(new (std::nothrow) char[kLine]);
    if (!line) return;
    const int size = snprintf(line.get(), kLine,
        "\nRAD_BENCH_NET {\"event\":\"%s\",\"uptime_ms\":%lu,\"attempt\":%lu,\"took_ms\":%lu,\"fixed_to\":%ld,"
        "\"priority\":%u,\"ran_ms\":[%lu,%lu],\"longest_run_ms\":[%lu,%lu],\"idle0_us\":%lu,\"idle1_us\":%lu,"
        "\"host_us\":%lu,\"reader_us\":%lu,\"reading_us\":%lu,\"monitor_us\":%lu,\"lent\":[%d,%d,%d]}\n",
        how, static_cast<unsigned long>(millis()), static_cast<unsigned long>(attempts.load()),
        static_cast<unsigned long>(millis() - beganMs.load()), static_cast<long>(xTaskGetAffinity(self)),
        static_cast<unsigned>(uxTaskPriorityGet(self)),
        static_cast<unsigned long>(ranMs[0].load()), static_cast<unsigned long>(ranMs[1].load()),
        static_cast<unsigned long>(longestRunMs[0].load()), static_cast<unsigned long>(longestRunMs[1].load()),
        most(BenchNet::Idle0), most(BenchNet::Idle1), most(BenchNet::Host), most(BenchNet::ReaderLoop),
        most(BenchNet::ReaderPublish), most(BenchNet::Monitor), lentAtMs.load(), lentForMs.load(), lentCore.load());
    if (size > 0) Serial.write(reinterpret_cast<const uint8_t *>(line.get()), min<size_t>(size, kLine - 1));
}

void onBegin(void *, esp_event_base_t, int32_t, void *) {
    clientTask = xTaskGetCurrentTaskHandle();
    beganMs = millis();
    attempts++;
    startWatching();
    connecting = true;
    Serial.printf("\nRAD_BENCH_NET {\"event\":\"connecting\",\"uptime_ms\":%lu}\n", static_cast<unsigned long>(millis()));
}
void onUp(void *, esp_event_base_t, int32_t, void *) {
    connecting = false;
    stopWatching("connected");
    ended++;
}
void onDown(void *, esp_event_base_t, int32_t, void *) {
    if (!connecting.exchange(false)) return;
    stopWatching("failed");
    ended++;
}

// Waits for the client's lock, which the client's own task holds until the
// connection is up, and so lends it this task's priority.
void lender(void *) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    if (lendWanted.load() && mqttClient != nullptr) {
        const uint32_t since = millis();
        lentAtMs = static_cast<int>(since - beganMs.load());
        esp_mqtt_client_get_outbox_size(mqttClient);
        lentForMs = static_cast<int>(millis() - since);
    }
    vTaskDelete(nullptr);
}

// One reconnect. Says so when the client has been computing for a while: a stop
// that is sent on that line arrives in the middle.
void reconnect(void *context) {
    const bool lend = context != nullptr;
    TaskHandle_t lending = nullptr;
    lendWanted = lend;
    if (lend) xTaskCreatePinnedToCore(lender, "benchLend", 2048, nullptr, kLentPriority, &lending, 0);
    const uint32_t before = ended.load();
    mqttPause();
    vTaskDelay(pdMS_TO_TICKS(500));
    mqttResume();
    const uint32_t since = millis();
    bool said = false, lent = false;
    while (ended.load() == before && millis() - since < 40000) {
        if (connecting.load()) {
            // Lend while it computes on the core where that does harm: the
            // reader's core 1, if it can get there at all.
            const bool fixed = xTaskGetAffinity(clientTask.load()) == 0;
            const int core = fixed ? 0 : 1;
            if (lend && !lent && streakMs[core].load() >= 4) {
                lent = true;
                lentCore = core;
                if (lending != nullptr) xTaskNotifyGive(lending);
            }
            const uint32_t streak = max<uint32_t>(streakMs[0].load(), streakMs[1].load());
            if (!said && streak >= 20) {
                said = true;
                Serial.printf("\nRAD_BENCH_NET {\"event\":\"busy\",\"after_ms\":%lu}\n",
                              static_cast<unsigned long>(millis() - beganMs.load()));
            }
        }
        vTaskDelay(1);
    }
    if (lend && !lent) {
        lendWanted = false;
        if (lending != nullptr) xTaskNotifyGive(lending);
        Serial.printf("\nRAD_BENCH_NET {\"event\":\"not_lent\"}\n");
    }
    if (ended.load() == before) Serial.printf("\nRAD_BENCH_NET {\"event\":\"timeout\"}\n");
    Serial.printf("\nRAD_BENCH_NET {\"event\":\"over\",\"stack_left\":%u}\n",
                  static_cast<unsigned>(uxTaskGetStackHighWaterMark(xTaskGetCurrentTaskHandle())));
    running = false;
    vTaskDelete(nullptr);
}
}  // namespace

void benchNetMark(BenchNet who) {
    if (!watching.load(std::memory_order_relaxed)) return;
    const size_t index = static_cast<size_t>(who);
    const uint32_t at = now();
    const uint32_t gap = at - last[index].exchange(at);
    if (gap > longest[index].load(std::memory_order_relaxed)) longest[index] = gap;
}

void benchNetRegister(esp_mqtt_client_handle_t client) {
    esp_mqtt_client_register_event(client, MQTT_EVENT_BEFORE_CONNECT, onBegin, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_CONNECTED, onUp, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_DISCONNECTED, onDown, nullptr);
}

bool benchNetCommand(const char *command) {
    const bool lend = strcmp(command, "benchlend") == 0;
    if (!lend && strcmp(command, "benchlink") != 0) return false;
    if (running.exchange(true)) {
        Serial.printf("RAD_BENCH_NET {\"event\":\"refused\",\"why\":\"one runs\"}\n");
        return true;
    }
    // Above the client's own priority of 5, below everything that matters, and
    // on either core, so that it sees the client wherever it runs.
    if (xTaskCreate(reconnect, "benchLink", 5120, lend ? reinterpret_cast<void *>(1) : nullptr, 6, nullptr) != pdPASS) {
        running = false;
        Serial.printf("RAD_BENCH_NET {\"event\":\"refused\",\"why\":\"no memory\"}\n");
    }
    return true;
}
