#pragma once
#include "esp_err.h"
struct esp_partition_t {
    unsigned size = 0;
};
inline const esp_partition_t *esp_ota_get_running_partition() { return nullptr; }
inline esp_err_t esp_partition_get_sha256(const esp_partition_t *,
                                          unsigned char *) {
    return ESP_FAIL;
}
