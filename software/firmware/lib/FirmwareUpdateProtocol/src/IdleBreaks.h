#pragma once

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <cstdint>

namespace firmware {

// Gives the idle task of core 0 a turn while the calling task computes without
// a wait: for 10 ms in every second the caller has the idle task's priority,
// and the two take turns.
//
// Our storage's certificate needs two P-384 signatures checked, one right after
// the other. Nothing of the idle task's priority runs in that time, and the
// watchdog warns after 5 s. Opening the connection takes 4 to 6 s at 240 MHz
// and 11 s at 160 MHz (Test Rig, 2026-12-24).
//
// Only for a task on core 0. The timer's task runs there too, with a higher
// priority, so its callback is never halfway through when this object goes.
class IdleBreaks {
  public:
    IdleBreaks()
        : task_(xTaskGetCurrentTaskHandle()),
          priority_(uxTaskPriorityGet(nullptr)) {
        esp_timer_create_args_t args = {};
        args.callback = next;
        args.arg = this;
        args.name = "idleBreaks";
        // Without the timer the caller works on as if this object weren't here.
        if (esp_timer_create(&args, &timer_) == ESP_OK)
            esp_timer_start_once(timer_, WORK_US);
    }
    ~IdleBreaks() {
        if (timer_ == nullptr) return;
        esp_timer_stop(timer_);
        esp_timer_delete(timer_);
        vTaskPrioritySet(task_, priority_);
    }
    IdleBreaks(const IdleBreaks &) = delete;
    IdleBreaks &operator=(const IdleBreaks &) = delete;

  private:
    static constexpr std::uint64_t WORK_US = 1000 * 1000;
    static constexpr std::uint64_t BREAK_US = 10 * 1000;

    static void next(void *arg) {
        auto &self = *static_cast<IdleBreaks *>(arg);
        self.onBreak_ = !self.onBreak_;
        vTaskPrioritySet(self.task_,
                         self.onBreak_ ? tskIDLE_PRIORITY : self.priority_);
        esp_timer_start_once(self.timer_, self.onBreak_ ? BREAK_US : WORK_US);
    }

    TaskHandle_t task_;
    UBaseType_t priority_;
    esp_timer_handle_t timer_ = nullptr;
    bool onBreak_ = false;
};

}  // namespace firmware
