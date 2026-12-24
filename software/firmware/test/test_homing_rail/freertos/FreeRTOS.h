#pragma once

// Stand-in for the simulated OSSM (rail.h). One task runs at a time, so a
// critical section needs nothing.

#include <cstdint>

#include "../rail.h"

using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskHandle_t = void *;
using TaskFunction_t = void (*)(void *);

#define pdPASS 1
#define pdFAIL 0
#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xffffffffu
#define pdMS_TO_TICKS(ms) (ms)
#define configMAX_PRIORITIES 25
#define configMINIMAL_STACK_SIZE 768

struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
inline void portENTER_CRITICAL(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL(portMUX_TYPE *) {}

struct RailMutex { bool taken = false; };
using SemaphoreHandle_t = RailMutex *;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new RailMutex; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t mutex, TickType_t ticks) {
    for (TickType_t waited = 0; mutex->taken; ++waited) {
        if (waited >= ticks) return pdFALSE;
        rail::waitMs(1);
    }
    mutex->taken = true;
    return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t mutex) {
    mutex->taken = false;
    return pdTRUE;
}
