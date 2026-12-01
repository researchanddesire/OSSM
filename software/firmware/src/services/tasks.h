#ifndef OSSM_SOFTWARE_TASKS_H
#define OSSM_SOFTWARE_TASKS_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace Tasks {
    // Declare variables as extern
    extern TaskHandle_t drawHelloTaskH;
    extern TaskHandle_t drawMenuTaskH;
    extern TaskHandle_t drawPlayControlsTaskH;
    extern TaskHandle_t drawPatternControlsTaskH;
    extern TaskHandle_t wmTaskH;
    extern TaskHandle_t drawPreflightTaskH;

    extern TaskHandle_t runHomingTaskH;
    extern TaskHandle_t runSimplePenetrationTaskH;
    extern TaskHandle_t runStrokeEngineTaskH;

    // Constants can stay in the header
    constexpr int stepperCore = 1;
    constexpr int operationTaskCore = 0;
    // The radio controller and Wi-Fi run on CPU0. On the stepper core the
    // bounded STEP refill runs first, below only the pulse driver. The
    // read-only HAT reader and BLE housekeeping (legacy commands, state
    // notifications, the lost-link ramp) use the time the refill leaves:
    // above it they starved the 16 ms STEP queue after live Speed edits.
    // The HAT's 512-byte receive buffer covers the refill's longest turns.
    constexpr UBaseType_t streamingPriority = configMAX_PRIORITIES - 4;
    constexpr UBaseType_t hatReaderPriority = streamingPriority - 1;
    constexpr UBaseType_t bleLoopPriority = streamingPriority - 2;

    // Start a motion mode's task. Internal RAM fragments while TLS sessions
    // come and go, so retry briefly before giving up; logs and returns false
    // if the task never starts.
    bool startOperation(TaskFunction_t task, const char *name,
                        uint32_t stackSize, TaskHandle_t *handle = nullptr,
                        void *context = nullptr, BaseType_t core = operationTaskCore,
                        UBaseType_t priority = configMAX_PRIORITIES - 1);
}

#endif  // OSSM_SOFTWARE_TASKS_H
