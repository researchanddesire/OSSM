#pragma once

// The clock of test_pattern_page: time passes in the waits of the page that
// runs. Both pages also use the display's lock from here.

#include <cstdint>

using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using TaskFunction_t = void (*)(void *);
using SemaphoreHandle_t = void *;

#define pdMS_TO_TICKS(ms) (ms)
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define tskNO_AFFINITY 0x7fffffff
#define configMINIMAL_STACK_SIZE 768

// One thread: nothing to lock out (services/knobLimit.cpp).
using portMUX_TYPE = int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) (void)(mux)
#define portEXIT_CRITICAL(mux) (void)(mux)

TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *wake, TickType_t period);
void vTaskDelete(TaskHandle_t task);
TaskHandle_t xTaskGetCurrentTaskHandle();
BaseType_t xTaskCreate(TaskFunction_t run, const char *name, uint32_t stackBytes, void *context,
                       UBaseType_t priority, TaskHandle_t *handle);
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *name, uint32_t stackBytes, void *context,
                                   UBaseType_t priority, TaskHandle_t *handle, BaseType_t core);
BaseType_t xSemaphoreTake(SemaphoreHandle_t lock, TickType_t ticks);
BaseType_t xSemaphoreGive(SemaphoreHandle_t lock);
