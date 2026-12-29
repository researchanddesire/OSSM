#pragma once

// The one number that services/forceLimit.cpp keeps.

#include <cstdint>

using esp_err_t = int;
using nvs_handle_t = int;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };
inline uint16_t keptNumber = 0;
inline esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *) { return 0; }
inline esp_err_t nvs_get_u16(nvs_handle_t, const char *, uint16_t *value) { return *value = keptNumber, 0; }
inline esp_err_t nvs_set_u16(nvs_handle_t, const char *, uint16_t value) { return keptNumber = value, 0; }
inline esp_err_t nvs_commit(nvs_handle_t) { return 0; }
inline void nvs_close(nvs_handle_t) {}
