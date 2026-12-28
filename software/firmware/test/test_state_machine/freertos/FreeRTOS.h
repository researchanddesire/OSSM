#pragma once

// FreeRTOS as far as the pages need it. It only notes the tasks it is asked
// for, has no memory when the test says so, and counts every wait.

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

extern bool memoryFree;
extern int waits;

BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *name, uint32_t stack,
                                   void *context, UBaseType_t priority, TaskHandle_t *handle,
                                   BaseType_t core);
inline void vTaskDelay(TickType_t) { ++waits; }
void pagePaused();  // a page's loop has made a pass
inline void vTaskDelayUntil(TickType_t *, TickType_t) {
    ++waits;
    pagePaused();
}
inline void vTaskDelete(TaskHandle_t) {}
inline TickType_t xTaskGetTickCount() { return 0; }
extern TaskHandle_t currentTask;
inline TaskHandle_t xTaskGetCurrentTaskHandle() { return currentTask; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) {
    ++waits;
    return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
