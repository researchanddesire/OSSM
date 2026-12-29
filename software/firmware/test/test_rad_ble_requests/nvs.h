#pragma once

// Settings that nobody keeps.

#include <cstdint>

using esp_err_t = int;
using nvs_handle_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_FAIL = -1;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };
inline esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *) { return ESP_FAIL; }
inline esp_err_t nvs_get_u8(nvs_handle_t, const char *, uint8_t *) { return ESP_FAIL; }
inline esp_err_t nvs_set_u8(nvs_handle_t, const char *, uint8_t) { return ESP_FAIL; }
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_FAIL; }
inline void nvs_close(nvs_handle_t) {}
