#ifndef OSSM_SOFTWARE_TASKS_H
#define OSSM_SOFTWARE_TASKS_H

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <atomic>

#include "mode_start.h"

namespace Tasks {
    // Declare variables as extern
    extern TaskHandle_t drawHelloTaskH;
    extern TaskHandle_t drawMenuTaskH;
    extern TaskHandle_t drawPlayControlsTaskH;
    extern TaskHandle_t drawPatternControlsTaskH;
    extern TaskHandle_t wmTaskH;
    extern TaskHandle_t drawPreflightTaskH;
    // The task that runs the OSSM's own button (main.cpp). Bluetooth pairing
    // opens only from a press handled on it, never from a remote's request.
    extern TaskHandle_t buttonTaskH;

    extern TaskHandle_t runHomingTaskH;
    extern TaskHandle_t runSimplePenetrationTaskH;
    extern TaskHandle_t runStrokeEngineTaskH;

    // Constants can stay in the header
    constexpr int stepperCore = 1;
    constexpr int operationTaskCore = 0;
    // The radio controller and Wi-Fi run on CPU0. On the stepper core the
    // drawn pattern's STEP refill comes first, below only the pulse driver.
    // The HAT reader (it mostly waits for the bus) and BLE housekeeping
    // (legacy commands, state notifications, the lost-link ramp) use the time
    // the refill leaves: each of them, when it ran above the refill, starved
    // the 16 ms STEP queue after live Speed edits. The HAT's 512-byte receive
    // buffer covers the refill's longest turn. The MQTT client's task has no
    // core of its own and computes for up to 0.3 s at a stretch when it
    // connects, so it has to stay below all of them (services/priorityLoan.h).
    constexpr UBaseType_t streamingPriority = configMAX_PRIORITIES - 4;
    constexpr UBaseType_t hatReaderPriority = streamingPriority - 1;
    constexpr UBaseType_t bleLoopPriority = streamingPriority - 2;
    constexpr UBaseType_t mqttClientPriority = 5;

    // Why the mode that opened does not move yet, for the play page.
    extern std::atomic<mode_start::State> modeStart;

    // Internal RAM fragments while TLS sessions come and go, so a mode asks for
    // a task this often, with this pause, before it gives up.
    constexpr int startAttempts = 20;
    constexpr uint32_t startPauseMs = 250;

    // Start a motion mode's task, with those attempts; logs and returns false
    // if the task never starts.
    bool startOperation(TaskFunction_t task, const char *name,
                        uint32_t stackSize, TaskHandle_t *handle = nullptr,
                        void *context = nullptr, BaseType_t core = operationTaskCore,
                        UBaseType_t priority = configMAX_PRIORITIES - 1);
}

#endif  // OSSM_SOFTWARE_TASKS_H
