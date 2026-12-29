#pragma once
// ESP-IDF's numbers (esp_system.h); the test says which one the chip gives.
using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
enum esp_reset_reason_t {
    ESP_RST_UNKNOWN,
    ESP_RST_POWERON,
    ESP_RST_EXT,
    ESP_RST_SW,
    ESP_RST_PANIC,
    ESP_RST_INT_WDT,
    ESP_RST_TASK_WDT,
    ESP_RST_WDT,
    ESP_RST_DEEPSLEEP,
    ESP_RST_BROWNOUT,
    ESP_RST_SDIO,
};
esp_reset_reason_t esp_reset_reason();
[[noreturn]] void esp_restart();
