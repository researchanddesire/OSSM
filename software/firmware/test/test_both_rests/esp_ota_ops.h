#pragma once
// The two program slots and the boot loader's mark, played by the test.
#include <cstdint>

#include "esp_system.h"

struct esp_partition_t {
    int slot;
};
struct esp_app_desc_t {
    uint8_t app_elf_sha256[32];
};
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *);
const esp_app_desc_t *esp_ota_get_app_description();
esp_err_t esp_ota_get_partition_description(const esp_partition_t *, esp_app_desc_t *);
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *);
esp_err_t esp_ota_mark_app_valid_cancel_rollback();
