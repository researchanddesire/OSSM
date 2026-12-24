#pragma once

enum esp_log_level_t { ESP_LOG_NONE, ESP_LOG_ERROR, ESP_LOG_WARN };
inline void esp_log_level_set(const char *, esp_log_level_t) {}
#define ESP_LOGW(tag, ...) snprintf(nullptr, 0, __VA_ARGS__)
