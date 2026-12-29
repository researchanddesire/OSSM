#pragma once

// One value in flash. A storage that is full takes no value, not even another
// one for the same key, but it can still erase (ESP-IDF: Storage::writeItem,
// Page::eraseItem). A broken one can't even be opened.

#include <cstdint>

using esp_err_t = int;
using nvs_handle_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_ERR_NVS_NOT_FOUND = 0x1102, ESP_ERR_NVS_NOT_ENOUGH_SPACE = 0x1105;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };

namespace flash {
inline bool there = false;
inline uint8_t stored = 0;
inline bool full = false;
inline bool broken = false;
inline int writes = 0;
}  // namespace flash

inline esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *) {
    return flash::broken ? ESP_ERR_NVS_NOT_FOUND : ESP_OK;
}
inline esp_err_t nvs_get_u8(nvs_handle_t, const char *, uint8_t *value) {
    if (!flash::there) return ESP_ERR_NVS_NOT_FOUND;
    *value = flash::stored;
    return ESP_OK;
}
inline esp_err_t nvs_set_u8(nvs_handle_t, const char *, uint8_t value) {
    if (flash::full) return ESP_ERR_NVS_NOT_ENOUGH_SPACE;
    flash::there = true;
    flash::stored = value;
    ++flash::writes;
    return ESP_OK;
}
inline esp_err_t nvs_erase_key(nvs_handle_t, const char *) {
    if (!flash::there) return ESP_ERR_NVS_NOT_FOUND;
    flash::there = false;
    ++flash::writes;
    return ESP_OK;
}
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}
