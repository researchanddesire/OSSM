#include "tasks.h"

#include <esp_heap_caps.h>
#include <esp_log.h>

namespace Tasks {
    TaskHandle_t drawHelloTaskH = nullptr;
    TaskHandle_t drawMenuTaskH = nullptr;
    TaskHandle_t drawPlayControlsTaskH = nullptr;
    TaskHandle_t drawPatternControlsTaskH = nullptr;
    TaskHandle_t wmTaskH = nullptr;
    TaskHandle_t drawPreflightTaskH = nullptr;
    TaskHandle_t buttonTaskH = nullptr;

    TaskHandle_t runHomingTaskH = nullptr;
    TaskHandle_t runSimplePenetrationTaskH = nullptr;
    TaskHandle_t runStrokeEngineTaskH = nullptr;

    std::atomic<mode_start::State> modeStart{mode_start::State::Ready};
}

bool Tasks::startOperation(TaskFunction_t task, const char *name,
                           uint32_t stackSize, TaskHandle_t *handle, void *context,
                           BaseType_t core, UBaseType_t priority) {
    if (mode_start::start(
            startAttempts,
            [&] {
                return xTaskCreatePinnedToCore(task, name, stackSize, context,
                                               priority, handle, core) == pdPASS;
            },
            [] { vTaskDelay(pdMS_TO_TICKS(startPauseMs)); },
            [](mode_start::State state) { modeStart = state; }))
        return true;
    ESP_LOGE("Tasks", "Could not create %s: internal free=%u largest=%u", name,
             static_cast<unsigned>(heap_caps_get_free_size(
                 MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(
                 MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    return false;
}
