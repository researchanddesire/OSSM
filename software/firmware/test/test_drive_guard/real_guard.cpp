// The stand-ins for the board around services/driveGuard.cpp.

#include <Arduino.h>
#undef abs
#undef min
#undef max
#undef round

#include "real_guard.h"

namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
struct SilentSerial {
    template <class... Values> void printf(const char *, const Values &...) {}
    void println(const char *) {}
} silentSerial;
struct portMUX_TYPE {};
}  // namespace
#define millis simulatedMillis
#define Serial silentSerial
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
#define ESP_LOGE(...) ((void)0)

#define VERSIONDEV  // with `guard set`
#include "../../src/services/driveGuard.cpp"

namespace {
void (*timerComes)(void *) = nullptr;
uint32_t timerMs = 0;
bool answers = true;
ossm_hat::Telemetry sample;
}  // namespace

esp_err_t esp_timer_create(const esp_timer_create_args_t *arguments, esp_timer_handle_t *handle) {
    timerComes = arguments->callback;
    *handle = &timerComes;
    return ESP_OK;
}
esp_err_t esp_timer_start_periodic(esp_timer_handle_t, uint64_t periodUs) {
    timerMs = static_cast<uint32_t>(periodUs / 1000);
    return ESP_OK;
}
namespace ossm_hat {
Telemetry telemetry() { return sample; }
}  // namespace ossm_hat
bool motor::hasHat() { return answers; }
void forceLimit::setGuardPercent(int) {}
int forceLimit::guardPercent() { return 100; }

namespace guard {
void begin() {
    driveGuard::begin();
    driveGuard::setPlaying(false);
    answers = true;
    reading(35, 24);
    driveGuard::consoleCommand("guard reset");
    runMs(20000);
}
void reading(float tempC, float volts) {
    sample.temperatureC = tempC;
    sample.voltage = volts;
}
void loseLink() { answers = false; }
void runMs(uint32_t ms) {
    for (const uint32_t end = nowMs + ms; nowMs < end;) {
        nowMs += timerMs;
        if (answers) sample.sampledMs = nowMs;
        timerComes(nullptr);
    }
}
const char *header() {
    static char text[24];
    driveGuard::headerText(text, sizeof(text));
    return text;
}
}  // namespace guard
