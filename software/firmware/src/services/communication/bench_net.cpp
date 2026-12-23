#include "bench_net.h"

#include <Arduino.h>
#include <atomic>
#include <cstring>
#include <esp_debug_helpers.h>
#include <esp_freertos_hooks.h>
#include <esp_timer.h>
#include <freertos/xtensa_context.h>
#include <soc/soc_memory_types.h>
#include "mqtt.h"
#include "nimble/nimble/include/nimble/nimble_npl.h"
#include "nimble/porting/nimble/include/nimble/nimble_port.h"

// What each core runs at this moment (freertos/tasks.c).
extern "C" void *volatile pxCurrentTCB[];
volatile bool benchNetWatchOff = false;

namespace {
constexpr size_t kWho = static_cast<size_t>(BenchNet::Count);
constexpr uint32_t kHostEveryUs = 5000;
constexpr UBaseType_t kLentPriority = 23;

std::atomic<bool> watching{false};
std::atomic<uint32_t> last[kWho], longest[kWho];
std::atomic<uint32_t> beganMs{0};
std::atomic<int> lentAtMs{-1}, lentForMs{-1}, lentCore{-1};
std::atomic<bool> lendWanted{false};
std::atomic<uint32_t> lentAtUs{0}, backs{0}, backAfterUs{0}, backFrom{0};
std::atomic<int> backCore{-1};
std::atomic<bool> connecting{false};
std::atomic<uint32_t> attempts{0}, ended{0};
// Counted by the tick interrupt of each core: milliseconds that the client's
// task ran there, how long it has been running now, and its longest run.
std::atomic<uint32_t> ranMs[2], streakMs[2], longestRunMs[2];
std::atomic<TaskHandle_t> clientTask{nullptr};
std::atomic<bool> running{false};
ble_npl_event hostEvent;
esp_timer_handle_t hostTimer = nullptr;
std::atomic<bool> pinWanted{false};

// Who the Bluetooth host waits for, looked at while it waits. Bench only: it
// reads other tasks' control blocks without a lock. The tasks are listed before
// the connection begins, so none of them ends meanwhile.
constexpr size_t kPcs = 9, kSeen = 9, kShots = 2;
constexpr uint32_t kShotAtUs[kShots] = {40000, 200000};
struct Seen {
    char name[configMAX_TASK_NAME_LEN];
    uint8_t running, own, locks, state;
    int core;
    uint32_t waitsOn;
    char kind;  // m a lock with an owner, q anything else, - nothing
    uint32_t pcs[kPcs];
};
struct Shot {
    uint32_t atMs, openUs, timerLateUs;
    char now[2][configMAX_TASK_NAME_LEN];
    uint8_t chain, count;
    Seen seen[kSeen];
};
Shot shots[kShots];
std::atomic<uint8_t> shotsTaken{0};
TaskStatus_t listed[44];
UBaseType_t listedCount = 0;
TaskHandle_t hostTask = nullptr;
std::atomic<void *> lastTick[2];  // what ran on each core at its last tick

const StaticTask_t *blockOf(TaskHandle_t task) { return reinterpret_cast<const StaticTask_t *>(task); }
bool readable(const void *at) { return esp_ptr_in_dram(at) && (reinterpret_cast<uintptr_t>(at) & 3) == 0; }
void nameOf(const void *task, char *out) {
    out[0] = '\0';
    if (!readable(task)) return;
    memcpy(out, static_cast<const StaticTask_t *>(task)->ucDummy7, configMAX_TASK_NAME_LEN);
    out[configMAX_TASK_NAME_LEN - 1] = '\0';
}

// The task that owns the lock this one waits for, or null.
TaskHandle_t look(TaskHandle_t task, Seen &seen) {
    const StaticTask_t *block = blockOf(task);
    memset(&seen, 0, sizeof seen);
    seen.kind = '-';
    nameOf(task, seen.name);
    seen.running = block->uxDummy5;
    seen.own = block->uxDummy12[0];
    seen.locks = block->uxDummy12[1];
    seen.core = block->xDummyCore == tskNO_AFFINITY ? -1 : block->xDummyCore;
    const bool runs = pxCurrentTCB[0] == task || pxCurrentTCB[1] == task;
    seen.state = runs ? 0 : static_cast<uint8_t>(eTaskGetState(task));
    TaskHandle_t owner = nullptr;
    // xEventListItem.pvContainer: a list inside the queue or lock it waits on,
    // 16 bytes in for senders, 36 for receivers (freertos/queue.c).
    const auto *list = static_cast<const uint8_t *>(block->xDummy3[1].pvDummy3[3]);
    if (!runs && readable(list) && readable(list - 36)) {
        const auto *queue = reinterpret_cast<const uint32_t *>(list - 36);
        seen.waitsOn = reinterpret_cast<uint32_t>(queue);
        seen.kind = 'q';
        const auto *holder = reinterpret_cast<const void *>(queue[2]);
        // A lock has no storage area: pcHead is null, and its owner follows.
        // Only a task that was there before the connection counts as one.
        for (UBaseType_t i = 0; queue[0] == 0 && i < listedCount; ++i) {
            if (listed[i].xHandle != holder) continue;
            seen.kind = 'm';
            owner = listed[i].xHandle;
        }
    }
    if (runs || !readable(block->pxDummy1)) return owner;
    esp_backtrace_frame_t frame = {};
    size_t count = 0;
    const auto *stopped = static_cast<const XtExcFrame *>(block->pxDummy1);
    if (stopped->exit != 0) {
        seen.pcs[count++] = stopped->pc;
        frame.sp = stopped->a1;
        frame.next_pc = stopped->a0;
    } else {
        // It yielded by itself (vPortYield in portasm.S): the frame is that
        // function's own stack, and only its return address is written to it.
        frame.sp = reinterpret_cast<uint32_t>(block->pxDummy1);
        frame.next_pc = static_cast<const XtSolFrame *>(block->pxDummy1)->pc;
    }
    while (count < kPcs && frame.next_pc != 0 && readable(reinterpret_cast<const void *>(frame.sp - 16))) {
        const bool sane = esp_backtrace_get_next_frame(&frame);
        seen.pcs[count++] = (frame.pc & 0x3fffffff) | 0x40000000;
        if (!sane) break;
    }
    return owner;
}

void takeShot(uint32_t openUs, uint32_t timerLateUs) {
    Shot &shot = shots[shotsTaken.load()];
    memset(&shot, 0, sizeof shot);
    shot.atMs = millis() - beganMs.load();
    shot.openUs = openUs;
    shot.timerLateUs = timerLateUs;
    for (int core = 0; core < 2; ++core) nameOf(lastTick[core].load(), shot.now[core]);
    TaskHandle_t chain[4] = {};
    TaskHandle_t next = hostTask;
    while (next != nullptr && shot.count < 4) {
        chain[shot.count] = next;
        const TaskHandle_t owner = look(next, shot.seen[shot.count++]);
        next = owner;
        for (size_t i = 0; i < shot.count; ++i) if (chain[i] == owner) next = nullptr;
    }
    shot.chain = shot.count;
    look(clientTask.load(), shot.seen[shot.count++]);
    // And everybody who owns a lock, or is ready on core 0 and gets no turn.
    for (UBaseType_t i = 0; i < listedCount && shot.count < kSeen; ++i) {
        const TaskHandle_t task = listed[i].xHandle;
        bool there = task == clientTask.load();
        for (size_t k = 0; k < shot.chain; ++k) there = there || chain[k] == task;
        const StaticTask_t *block = blockOf(task);
        const bool starved = block->uxDummy12[0] > 0 && block->uxDummy12[0] < 5 && block->xDummyCore == 0 &&
                             eTaskGetState(task) == eReady;
        if (!there && (block->uxDummy12[1] > 0 || starved)) look(task, shot.seen[shot.count++]);
    }
    shotsTaken++;
}

void printShots() {
    for (uint8_t s = 0; s < shotsTaken.load(); ++s) {
        const Shot &shot = shots[s];
        Serial.printf("\nRAD_BENCH_WAIT {\"at_ms\":%lu,\"open_us\":%lu,\"timer_late_us\":%lu,\"now\":[\"%s\",\"%s\"],\"chain\":%u}\n",
                      static_cast<unsigned long>(shot.atMs), static_cast<unsigned long>(shot.openUs),
                      static_cast<unsigned long>(shot.timerLateUs), shot.now[0], shot.now[1], shot.chain);
        for (uint8_t i = 0; i < shot.count; ++i) {
            const Seen &seen = shot.seen[i];
            char line[240];
            int size = snprintf(line, sizeof line,
                "RAD_BENCH_TASK {\"task\":\"%s\",\"running\":%u,\"own\":%u,\"locks\":%u,\"core\":%d,\"state\":%u,\"on\":\"%c%lx\",\"pcs\":\"",
                seen.name, seen.running, seen.own, seen.locks, seen.core, seen.state, seen.kind,
                static_cast<unsigned long>(seen.waitsOn));
            for (size_t p = 0; p < kPcs && seen.pcs[p] != 0 && size > 0 && size < static_cast<int>(sizeof line) - 14; ++p)
                size += snprintf(line + size, sizeof line - size, "%s%lx", p ? " " : "", static_cast<unsigned long>(seen.pcs[p]));
            Serial.printf("%s\"}\n", line);
        }
    }
}

uint32_t now() { return static_cast<uint32_t>(esp_timer_get_time()); }

void IRAM_ATTR tick(int core) {
    lastTick[core].store(pxCurrentTCB[core], std::memory_order_relaxed);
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
void askHost(void *) {
    const uint32_t late = now() - last[static_cast<size_t>(BenchNet::HostTimer)].load();
    benchNetMark(BenchNet::HostTimer);
    const uint32_t open = now() - last[static_cast<size_t>(BenchNet::Host)].load();
    const uint8_t taken = shotsTaken.load();
    if (hostTask != nullptr && taken < kShots && open > kShotAtUs[taken]) takeShot(open, late);
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &hostEvent);
}

void startWatching() {
    for (size_t who = 0; who < kWho; ++who) {
        last[who] = now();
        longest[who] = 0;
    }
    lentAtMs = lentForMs = lentCore = backCore = -1;
    lentAtUs = backs = backAfterUs = backFrom = 0;
    shotsTaken = 0;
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
    static char line[560];
    const int size = snprintf(line, sizeof line,
        "\nRAD_BENCH_NET {\"event\":\"%s\",\"uptime_ms\":%lu,\"attempt\":%lu,\"took_ms\":%lu,\"fixed_to\":%ld,"
        "\"priority\":%u,\"ran_ms\":[%lu,%lu],\"longest_run_ms\":[%lu,%lu],\"idle0_us\":%lu,\"idle1_us\":%lu,"
        "\"host_us\":%lu,\"timer_us\":%lu,\"watch\":%s,\"reader_us\":%lu,\"reading_us\":%lu,\"monitor_us\":%lu,\"lent\":[%d,%d,%d],\"back\":[%lu,%lu,%d,%lu]}\n",
        how, static_cast<unsigned long>(millis()), static_cast<unsigned long>(attempts.load()),
        static_cast<unsigned long>(millis() - beganMs.load()), static_cast<long>(xTaskGetAffinity(self)),
        static_cast<unsigned>(uxTaskPriorityGet(self)),
        static_cast<unsigned long>(ranMs[0].load()), static_cast<unsigned long>(ranMs[1].load()),
        static_cast<unsigned long>(longestRunMs[0].load()), static_cast<unsigned long>(longestRunMs[1].load()),
        most(BenchNet::Idle0), most(BenchNet::Idle1), most(BenchNet::Host), most(BenchNet::HostTimer),
        benchNetWatchOff ? "false" : "true", most(BenchNet::ReaderLoop),
        most(BenchNet::ReaderPublish), most(BenchNet::Monitor), lentAtMs.load(), lentForMs.load(), lentCore.load(),
        static_cast<unsigned long>(backs.load()), static_cast<unsigned long>(backAfterUs.load()), backCore.load(),
        static_cast<unsigned long>(backFrom.load()));
    if (size > 0) Serial.write(reinterpret_cast<const uint8_t *>(line), min<size_t>(size, sizeof line - 1));
    printShots();
}

void onBegin(void *, esp_event_base_t, int32_t, void *) {
    clientTask = xTaskGetCurrentTaskHandle();
    // What CONFIG_MQTT_USE_CORE_0 does, for one connection. The short sleep
    // lets the scheduler see it.
    reinterpret_cast<StaticTask_t *>(clientTask.load())->xDummyCore = pinWanted.load() ? 0 : tskNO_AFFINITY;
    vTaskDelay(2);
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
        lentAtUs = now();
        esp_mqtt_client_get_outbox_size(mqttClient);
        lentForMs = static_cast<int>(millis() - since);
    }
    vTaskDelete(nullptr);
}

// One reconnect. Says so when the client has been computing for a while: a stop
// that is sent on that line arrives in the middle.
void reconnect(void *context) {
    // 0 not at all, 1 while it computes on core 1, 2 while it computes on core 0
    const unsigned how = static_cast<unsigned>(reinterpret_cast<uintptr_t>(context));
    const bool lend = how != 0;
    TaskHandle_t lending = nullptr;
    lendWanted = lend;
    if (lend) xTaskCreatePinnedToCore(lender, "benchLend", 2048, nullptr, kLentPriority, &lending, 0);
    const uint32_t before = ended.load();
    mqttPause();
    vTaskDelay(pdMS_TO_TICKS(500));
    hostTask = xTaskGetHandle("nimble_host");
    listedCount = uxTaskGetSystemState(listed, sizeof listed / sizeof listed[0], nullptr);
    mqttResume();
    const uint32_t since = millis();
    bool said = false, lent = false;
    while (ended.load() == before && millis() - since < 40000) {
        if (connecting.load()) {
            // Lend while it computes on the core where that does harm: the
            // reader's core 1, if it can get there at all.
            const bool fixed = xTaskGetAffinity(clientTask.load()) == 0;
            const int core = fixed || how == 2 ? 0 : 1;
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

void benchNetTakenBack(unsigned lent) {
    const uint32_t since = lentAtUs.load();
    // The first one after the loan made on purpose; loans from the network's
    // own tasks are only counted.
    if (since != 0 && backAfterUs.load() == 0 && lent == kLentPriority) {
        backAfterUs = now() - since;
        backCore = streakMs[0].load() > 0 ? 0 : streakMs[1].load() > 0 ? 1 : -1;
    }
    backs++;
    if (lent > backFrom.load()) backFrom = lent;
}

void benchRoundBegins() {
    clientTask = xTaskGetCurrentTaskHandle();
    hostTask = nullptr;  // no pictures of who waits for whom
    beganMs = millis();
    Serial.printf("\nRAD_BENCH_NET {\"event\":\"asking\",\"uptime_ms\":%lu}\n", static_cast<unsigned long>(millis()));
    startWatching();
}

void benchRoundEnds(int status) {
    stopWatching(status == 200 ? "answered" : "not_answered");
}

void benchNetRegister(esp_mqtt_client_handle_t client) {
    esp_mqtt_client_register_event(client, MQTT_EVENT_BEFORE_CONNECT, onBegin, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_CONNECTED, onUp, nullptr);
    esp_mqtt_client_register_event(client, MQTT_EVENT_DISCONNECTED, onDown, nullptr);
}

bool benchNetCommand(const char *command) {
    const bool pin = strcmp(command, "benchpin") == 0, unpin = strcmp(command, "benchfree") == 0;
    const bool off = strcmp(command, "benchwatchoff") == 0, on = strcmp(command, "benchwatchon") == 0;
    if (pin || unpin) pinWanted = pin;
    if (off || on) benchNetWatchOff = off;
    if (pin || unpin || off || on) {
        Serial.printf("\nRAD_BENCH_NET {\"event\":\"set\",\"pin\":%s,\"watch\":%s}\n",
                      pinWanted.load() ? "true" : "false", benchNetWatchOff ? "false" : "true");
        return true;
    }
    if (strcmp(command, "benchround") == 0) {
        if (running.load() || connecting.load()) Serial.printf("\nRAD_BENCH_NET {\"event\":\"refused\",\"why\":\"one runs\"}\n");
        else pages::benchPairingRound();
        return true;
    }
    const unsigned lend = strcmp(command, "benchlend") == 0 ? 1 : strcmp(command, "benchlend0") == 0 ? 2 : 0;
    if (lend == 0 && strcmp(command, "benchlink") != 0) return false;
    if (running.exchange(true)) {
        Serial.printf("RAD_BENCH_NET {\"event\":\"refused\",\"why\":\"one runs\"}\n");
        return true;
    }
    // Above the client's own priority of 5, below everything that matters, and
    // on either core, so that it sees the client wherever it runs.
    if (xTaskCreate(reconnect, "benchLink", 5120, reinterpret_cast<void *>(static_cast<uintptr_t>(lend)), 6, nullptr) != pdPASS) {
        running = false;
        Serial.printf("RAD_BENCH_NET {\"event\":\"refused\",\"why\":\"no memory\"}\n");
    }
    return true;
}
