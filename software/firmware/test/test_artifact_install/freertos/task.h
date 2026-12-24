#pragma once

#include "FreeRTOS.h"

using TaskHandle_t = void *;

TaskHandle_t xTaskGetCurrentTaskHandle();
UBaseType_t uxTaskPriorityGet(TaskHandle_t);
void vTaskPrioritySet(TaskHandle_t, UBaseType_t);
