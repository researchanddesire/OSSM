#pragma once

// FreeRTOS as far as a request needs it: a task that it asks for runs at once,
// to its end, and a wait takes no time.

#include <cstdint>

using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskFunction_t = void (*)(void *);
using TaskHandle_t = void *;
using SemaphoreHandle_t = void *;

#define pdMS_TO_TICKS(ms) (ms)
#define portTICK_PERIOD_MS 1
#define pdTRUE 1
#define pdPASS 1
#define tskNO_AFFINITY 0x7fffffff
#define configMAX_PRIORITIES 25
#define configMINIMAL_STACK_SIZE 768

inline BaseType_t xTaskCreate(TaskFunction_t run, const char *, uint32_t, void *context, UBaseType_t,
                              TaskHandle_t *) {
    run(context);
    return pdPASS;
}
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *name, uint32_t stack, void *context,
                                          UBaseType_t priority, TaskHandle_t *handle, BaseType_t) {
    return xTaskCreate(run, name, stack, context, priority, handle);
}
inline void vTaskDelay(TickType_t) {}
inline void vTaskDelayUntil(TickType_t *, TickType_t) {}
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskDelete(TaskHandle_t) {}
// A task without an end ends here, where it would wait for its next turn.
struct TurnOver {};
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) { throw TurnOver{}; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return nullptr; }
inline UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 8192; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
