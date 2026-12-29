#pragma once

// One value in flash. A storage that is full takes no value, not even another
// one for the same key, but it can still erase (ESP-IDF: Storage::writeItem,
// Page::eraseItem). A broken one can't even be opened. The power can go at any
// write.

#include <cstring>
#include <vector>

#include "esp_system.h"

using nvs_handle_t = int;
constexpr esp_err_t ESP_ERR_NVS_NOT_FOUND = 0x1102, ESP_ERR_NVS_NOT_ENOUGH_SPACE = 0x1105;
enum nvs_open_mode_t { NVS_READONLY, NVS_READWRITE };

struct PowerCut {};

namespace flash {
inline std::vector<unsigned char> stored;  // empty: nothing there
inline int writes = 0;
// These writes find no room, by number.
inline int fullFrom = 1 << 30;
inline int fullTo = 1 << 30;
inline bool broken = false;
// The power goes at this write, before or after it is in flash.
inline int cutAt = -1;
inline bool cutAfterwards = false;

inline void reset() {
    stored.clear();
    writes = 0;
    fullFrom = fullTo = 1 << 30;
    broken = cutAfterwards = false;
    cutAt = -1;
}
}  // namespace flash

inline esp_err_t nvs_open(const char *, nvs_open_mode_t mode, nvs_handle_t *) {
    if (flash::broken) return ESP_ERR_NVS_NOT_FOUND;
    return mode == NVS_READONLY && flash::stored.empty() ? ESP_ERR_NVS_NOT_FOUND : ESP_OK;
}
inline esp_err_t nvs_get_blob(nvs_handle_t, const char *, void *value, size_t *size) {
    if (flash::stored.empty() || flash::stored.size() > *size) return ESP_ERR_NVS_NOT_FOUND;
    std::memcpy(value, flash::stored.data(), flash::stored.size());
    *size = flash::stored.size();
    return ESP_OK;
}
inline esp_err_t nvs_set_blob(nvs_handle_t, const char *, const void *value, size_t size) {
    const int number = flash::writes++;
    if (number == flash::cutAt && !flash::cutAfterwards) throw PowerCut();
    if (number >= flash::fullFrom && number < flash::fullTo) return ESP_ERR_NVS_NOT_ENOUGH_SPACE;
    const auto *bytes = static_cast<const unsigned char *>(value);
    flash::stored.assign(bytes, bytes + size);
    if (number == flash::cutAt) throw PowerCut();
    return ESP_OK;
}
inline esp_err_t nvs_erase_key(nvs_handle_t, const char *) {
    if (flash::stored.empty()) return ESP_ERR_NVS_NOT_FOUND;
    flash::stored.clear();
    return ESP_OK;
}
inline esp_err_t nvs_commit(nvs_handle_t) { return ESP_OK; }
inline void nvs_close(nvs_handle_t) {}
inline const char *esp_err_to_name(esp_err_t) { return ""; }
