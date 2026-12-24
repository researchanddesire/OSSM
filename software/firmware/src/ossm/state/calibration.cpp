#include "calibration.h"

#include <esp_log.h>

CalibrationState calibration;

void logHomeDropped(const char *why) {
    ESP_LOGW("Home", "Home dropped: %s", why);
    Serial.printf("HOME,dropped,ms=%lu,why=%s\n", static_cast<unsigned long>(millis()), why);
}
