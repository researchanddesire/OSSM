#pragma once

// Settings that nobody keeps, except for the drawings on the OSSM.

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>

using esp_err_t = int;
using nvs_handle_t = int;
constexpr esp_err_t ESP_OK = 0, ESP_FAIL = -1, ESP_ERR_NVS_NOT_FOUND = 1, ESP_ERR_NVS_INVALID_LENGTH = 2;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };
inline std::map<std::string, std::string> savedDrawings;
inline esp_err_t nvs_open(const char *name, nvs_open_mode_t, nvs_handle_t *) {
    return std::string(name) == "drawnPattern" ? ESP_OK : ESP_FAIL;
}
inline esp_err_t nvs_get_blob(nvs_handle_t, const char *key, void *out, size_t *size) {
    const auto found = savedDrawings.find(key);
    if (found == savedDrawings.end()) return ESP_ERR_NVS_NOT_FOUND;
    if (out != nullptr) std::memcpy(out, found->second.data(), std::min(*size, found->second.size()));
    *size = found->second.size();
    return ESP_OK;
}
inline esp_err_t nvs_get_u8(nvs_handle_t, const char *, uint8_t *) { return ESP_FAIL; }
inline esp_err_t nvs_set_u8(nvs_handle_t, const char *, uint8_t) { return ESP_FAIL; }
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_FAIL; }
inline void nvs_close(nvs_handle_t) {}
