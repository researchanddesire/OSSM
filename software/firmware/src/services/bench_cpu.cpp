#include "bench_cpu.h"

#include <Arduino.h>
#include <cstring>
#include <esp_timer.h>

BenchPartTime benchParts[static_cast<int>(BenchPart::Count)];

namespace {
const char *const names[] = {
    "IDLE0", "IDLE1", "esp_timer", "ossmHat", "nimble_host", "nimbleLoop", "btController", "wifi", "tiT",
    "mqtt_task", "sys_evt", "arduino_events", "StepperTask", "Stroking", "startStrokeEngi", "startStreamingT", "drawnPlan",
    "drawPlayControl",
    "drawMenuTask", "headerBar", "buttonTask", "motorSafety", "motorSafetyRepo", "serialIdentity", "rad-ble-v1",
    "ipc0", "ipc1", "Tmr Svc", "loopTask"};
constexpr size_t count = sizeof(names) / sizeof(names[0]);
uint32_t ran[count];
char line[1500];
}  // namespace

bool benchCpuCommand(const char *command) {
    if (strcmp(command, "benchcpu") != 0) return false;
    // Taken first, printed after. One name after the other: a single look at all
    // tasks would hold the interrupts back for too long while something moves.
    const uint64_t at = esp_timer_get_time();
    BenchPartTime parts[static_cast<int>(BenchPart::Count)];
    memcpy(parts, benchParts, sizeof parts);
    for (size_t i = 0; i < count; ++i) {
        ran[i] = 0;
        if (const TaskHandle_t task = xTaskGetHandle(names[i])) {
            TaskStatus_t info;
            vTaskGetInfo(task, &info, pdFALSE, eReady);
            ran[i] = info.ulRunTimeCounter;
        }
    }
    int used = snprintf(line, sizeof line, "\nRAD_BENCH_CPU {\"us\":%llu,\"took_us\":%lu,\"mhz\":%lu,\"parts\":[",
                        static_cast<unsigned long long>(at), static_cast<unsigned long>(esp_timer_get_time() - at),
                        static_cast<unsigned long>(getCpuFrequencyMhz()));
    for (size_t i = 0; i < static_cast<size_t>(BenchPart::Count); ++i)
        used += snprintf(line + used, sizeof line - used, "%s[%lu,%lu,%lu]", i ? "," : "",
                         static_cast<unsigned long>(parts[i].cycles), static_cast<unsigned long>(parts[i].runs),
                         static_cast<unsigned long>(parts[i].longest));
    used += snprintf(line + used, sizeof line - used, "],\"tasks\":[");
    for (size_t i = 0; i < count; ++i)
        used += snprintf(line + used, sizeof line - used, "%s[\"%s\",%lu]", i ? "," : "", names[i],
                         static_cast<unsigned long>(ran[i]));
    used += snprintf(line + used, sizeof line - used, "]}\n");
    Serial.write(reinterpret_cast<const uint8_t *>(line), used);
    return true;
}
