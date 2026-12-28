#include "bench_force.h"

#include <Arduino.h>
#include <atomic>
#include <cstring>
#include <esp_system.h>
#include <esp_timer.h>

namespace {
constexpr unsigned kMost = 16;
enum Step : uint8_t { Off, Waiting, Raised, Taken, Planned };
struct One {
    uint32_t taken, planned, out;  // us after the limit went off
    uint16_t queued;               // us of older rows still at the driver then, 65535 when not known
    uint16_t ahead;                // rows that were ready and still went out first
};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
std::atomic<uint8_t> step{Off};
std::atomic<bool> limited{false};
uint32_t raisedAt, takenAt, plannedAt, dueAt, plannedRow, rowsAhead;
unsigned wanted = 0, have = 0, missed = 0;
One ones[kMost];
esp_timer_handle_t timer = nullptr;

// The firmware reads the motor's current in the timer task every 5 ms, and the limit goes off there. So it does here, at no fixed place within a tick.
void look(void *) {
    portENTER_CRITICAL(&lock);
    const uint32_t now = micros();
    if (step == Taken && now - takenAt > 60000) {  // the drawing was on its way back and took no notice
        ++missed;
        dueAt = now + 70000 + esp_random() % 100000;
        step = Waiting;
    }
    if (step == Waiting && static_cast<int32_t>(now - dueAt) >= 0) {
        raisedAt = now;
        step = Raised;
    }
    const bool more = step != Off;
    portEXIT_CRITICAL(&lock);
    if (more) esp_timer_start_once(timer, 4500 + esp_random() % 1000);
}
}  // namespace

bool benchForceLimited(bool real) { return real || limited.load(); }

bool benchForceYield(bool real) {
    if (step.load() != Raised) return real;
    portENTER_CRITICAL(&lock);
    takenAt = micros();
    step = Taken;
    portEXIT_CRITICAL(&lock);
    return true;
}

void benchForcePlanned(uint32_t first, uint32_t accepted) {
    if (step.load() != Taken) return;
    portENTER_CRITICAL(&lock);
    if (step == Taken) {
        plannedAt = micros();
        plannedRow = first;
        rowsAhead = first - accepted;
        step = Planned;
    }
    portEXIT_CRITICAL(&lock);
}

void benchForceRow(uint32_t first, uint32_t rows, uint32_t atUs, uint16_t queuedUs) {
    if (step.load() != Planned || plannedRow - first >= rows) return;
    portENTER_CRITICAL(&lock);
    if (step == Planned) {
        if (have < kMost)
            ones[have++] = {takenAt - raisedAt, plannedAt - raisedAt, atUs - raisedAt, queuedUs, static_cast<uint16_t>(rowsAhead)};
        dueAt = micros() + 3000000 + esp_random() % 1500000;  // by then the drawing has come back for the carriage
        step = have < wanted ? Waiting : Off;
    }
    portEXIT_CRITICAL(&lock);
}

bool benchForceCommand(const char *command) {
    if (strncmp(command, "benchforce", 10) != 0 || (command[10] != '\0' && command[10] != ' ')) return false;
    if (command[10] == ' ') {
        const int count = atoi(command + 11);
        if (timer == nullptr) {
            const esp_timer_create_args_t args = {look, nullptr, ESP_TIMER_TASK, "bench_force", true};
            if (esp_timer_create(&args, &timer) != ESP_OK) timer = nullptr;
        }
        if (timer != nullptr) {
            esp_timer_stop(timer);
            portENTER_CRITICAL(&lock);
            wanted = count < 0 ? 0 : count > int(kMost) ? kMost : count;
            have = missed = 0;
            dueAt = micros() + 300000;
            step = wanted ? Waiting : Off;
            limited = wanted != 0;  // stays on after the last one: a held drawing waits for its carriage
            portEXIT_CRITICAL(&lock);
            if (wanted) esp_timer_start_once(timer, 5000);
        }
    }
    static One copy[kMost];
    portENTER_CRITICAL(&lock);
    memcpy(copy, ones, sizeof copy);
    const unsigned n = have, lost = missed, all = wanted, at = step;
    portEXIT_CRITICAL(&lock);
    static char line[900];
    int used = snprintf(line, sizeof line, "\nRAD_BENCH_FORCE {\"ready\":%d,\"wanted\":%u,\"have\":%u,\"missed\":%u,\"step\":%u,\"ones\":[",
                        timer != nullptr, all, n, lost, at);
    for (unsigned i = 0; i < n; ++i)
        used += snprintf(line + used, sizeof line - used, "%s[%lu,%lu,%lu,%u,%u]", i ? "," : "", static_cast<unsigned long>(copy[i].taken),
                         static_cast<unsigned long>(copy[i].planned), static_cast<unsigned long>(copy[i].out), copy[i].queued, copy[i].ahead);
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
    return true;
}
