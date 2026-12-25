#pragma once

// The one timer of services/driveGuard.cpp. real_guard.cpp lets it come.

#include <cstdint>

using esp_err_t = int;
using esp_timer_handle_t = void *;
constexpr esp_err_t ESP_OK = 0;
enum esp_timer_dispatch_t { ESP_TIMER_TASK };
struct esp_timer_create_args_t {
    void (*callback)(void *);
    void *arg;
    esp_timer_dispatch_t dispatch_method;
    const char *name;
};
esp_err_t esp_timer_create(const esp_timer_create_args_t *arguments, esp_timer_handle_t *timer);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t periodUs);
