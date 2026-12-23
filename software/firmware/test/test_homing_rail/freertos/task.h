#pragma once

// Stand-in for the simulated OSSM (rail.h).

#include "FreeRTOS.h"

inline TickType_t xTaskGetTickCount() { return static_cast<TickType_t>(rail::nowMs()); }
inline void vTaskDelay(TickType_t ticks) { rail::waitMs(ticks); }
inline void vTaskDelayUntil(TickType_t *wake, TickType_t ticks) {
    *wake += ticks;
    rail::waitMs(*wake - xTaskGetTickCount());
}
inline void vTaskDelete(TaskHandle_t) { throw rail::TaskEnds{}; }
inline UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 0; }
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task, const char *, uint32_t, void *context,
                                          UBaseType_t, TaskHandle_t *, BaseType_t) {
    rail::startTask([task, context] { task(context); });
    return pdPASS;
}
