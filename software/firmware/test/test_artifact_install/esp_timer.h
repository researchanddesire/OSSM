#pragma once

#include <cstdint>

#include "esp_err.h"

struct esp_timer;
using esp_timer_handle_t = esp_timer *;

struct esp_timer_create_args_t {
    void (*callback)(void *);
    void *arg;
    const char *name;
};

esp_err_t esp_timer_create(const esp_timer_create_args_t *,
                           esp_timer_handle_t *);
esp_err_t esp_timer_start_once(esp_timer_handle_t, std::uint64_t);
esp_err_t esp_timer_stop(esp_timer_handle_t);
esp_err_t esp_timer_delete(esp_timer_handle_t);
