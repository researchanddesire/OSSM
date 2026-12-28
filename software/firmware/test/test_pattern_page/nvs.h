#pragma once
// The device's storage, as far as the play page asks for it: one byte.

#include <cstdint>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
using nvs_handle_t = uint32_t;
enum { NVS_READONLY, NVS_READWRITE };

inline uint8_t storedByte = 0;

inline esp_err_t nvs_open(const char *, int, nvs_handle_t *) { return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
inline esp_err_t nvs_get_u8(nvs_handle_t, const char *, uint8_t *value) {
    *value = storedByte;
    return ESP_OK;
}
inline esp_err_t nvs_set_u8(nvs_handle_t, const char *, uint8_t value) {
    storedByte = value;
    return ESP_OK;
}
