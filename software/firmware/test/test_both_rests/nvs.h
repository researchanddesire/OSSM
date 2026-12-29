#pragma once

// The values of both rules in flash, each under its own key.

#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "esp_system.h"

using nvs_handle_t = int;
constexpr esp_err_t ESP_ERR_NVS_NOT_FOUND = 0x1102;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };

namespace flash {
inline std::map<std::string, std::vector<uint8_t>> stored;
}

inline esp_err_t nvs_open(const char *, nvs_open_mode_t, nvs_handle_t *) { return ESP_OK; }
inline esp_err_t nvs_get_blob(nvs_handle_t, const char *key, void *value, size_t *size) {
    const auto entry = flash::stored.find(key);
    if (entry == flash::stored.end() || entry->second.size() > *size) return ESP_ERR_NVS_NOT_FOUND;
    *size = entry->second.size();
    std::memcpy(value, entry->second.data(), *size);
    return ESP_OK;
}
inline esp_err_t nvs_set_blob(nvs_handle_t, const char *key, const void *value, size_t size) {
    const auto *bytes = static_cast<const uint8_t *>(value);
    flash::stored[key].assign(bytes, bytes + size);
    return ESP_OK;
}
inline esp_err_t nvs_get_u8(nvs_handle_t handle, const char *key, uint8_t *value) {
    size_t size = 1;
    return nvs_get_blob(handle, key, value, &size);
}
inline esp_err_t nvs_set_u8(nvs_handle_t handle, const char *key, uint8_t value) {
    return nvs_set_blob(handle, key, &value, 1);
}
inline esp_err_t nvs_erase_key(nvs_handle_t, const char *key) {
    return flash::stored.erase(key) ? ESP_OK : ESP_ERR_NVS_NOT_FOUND;
}
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}
inline const char *esp_err_to_name(esp_err_t) { return ""; }
