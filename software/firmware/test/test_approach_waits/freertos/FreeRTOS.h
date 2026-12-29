#pragma once

// The clock of test_approach_waits: time passes in the waits of the mode that
// runs.

#include <cstdint>

using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using TaskFunction_t = void (*)(void *);
using SemaphoreHandle_t = void *;
struct portMUX_TYPE {};

#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#define pdMS_TO_TICKS(ms) (ms)
#define pdTRUE 1
#define pdFALSE 0
#define configMINIMAL_STACK_SIZE 768

TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *wake, TickType_t period);
void vTaskDelete(TaskHandle_t task);
