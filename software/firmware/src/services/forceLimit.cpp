#include "forceLimit.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>

#include "constants/Config.h"
#include "force_limit_logic.h"
#include "ossm/state/settings.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/motor.h"
#include "services/ossmHat.h"
#include "services/stepper.h"

namespace forceLimit {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
force_limit::Limiter limiter;
// millis() of the yield nobody has taken yet, 0 for none (a yield at
// exactly 0 ms is stored as 1).
std::atomic<uint32_t> yieldAtMs{0};
std::atomic<bool> restartPending{false};
std::atomic<float> scale{1.0f};
std::atomic<float> lastAmps{0.0f};
std::atomic<bool> started{false};

struct Reading {
    uint32_t sequence = 0;
    float amps = NAN;
};

bool readHat(Reading &out) {
#if OSSM_HAT_SERIAL_BACKEND
    OssmHatTelemetry sample;
    if (!readOssmHatTelemetry(sample)) return false;
    out.sequence = sample.sequence;
    out.amps = sample.currentAmps;
#else
    const auto sample = ossm_hat::telemetry();
    out.sequence = sample.sampledMs;
    out.amps = sample.currentAmps;
#endif
    return true;
}

float ceilingNow() {
    return force_limit::ceilingAmps(settings.force, Config::Hat::forceLimitMinimumAmps,
                                    Config::Hat::forceLimitMaximumAmps);
}

void watch(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        if (!motor::hasHat()) {
            scale = 1.0f;
            yieldAtMs = 0;
            vTaskDelay(pdMS_TO_TICKS(250));
            wake = xTaskGetTickCount();
            continue;
        }
        const float ceiling = ceilingNow();
        const uint32_t now = millis();
        Reading reading;
        const bool fresh = readHat(reading);
        bool yield = false;
        portENTER_CRITICAL(&mux);
        if (restartPending.exchange(false)) limiter.reset();
        if (fresh) yield = limiter.sample(reading.sequence, now, reading.amps, ceiling);
        limiter.tick(now, ceiling);
        const float next = limiter.speedScale();
        portEXIT_CRITICAL(&mux);
        scale = next;
        if (fresh) lastAmps = reading.amps;
        if (yield) {
            // A drawn pattern is a timed pulse stream with no stroke to end:
            // brake it the way a Stop does. Other modes end their stroke.
            if (streaming::drawnPatternActive()) streaming::brakeDrawnPattern("force_limit");
            else yieldAtMs = now ? now : 1;
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

}  // namespace

bool available() {
    if (!motor::hasHat()) return false;
    // The watcher starts the first time a HAT answers, so a machine without
    // one never spends the stack. Internal RAM is what TLS runs short of.
    if (!started.exchange(true) &&
        xTaskCreatePinnedToCore(watch, "forceLimit", 4096, nullptr, 5, nullptr, 0) != pdPASS) {
        started = false;
        ESP_LOGE("ForceLimit", "Could not start the force limit watcher");
    }
    return started.load();
}

float speedScale() { return available() ? scale.load() : 1.0f; }

bool takeYield() {
    // A yield belongs to the stroke that was running when the ceiling was
    // passed. A mode that was paused then must not end a later stroke with it.
    const uint32_t at = yieldAtMs.exchange(0);
    return at != 0 && force_limit::yieldCurrent(at, millis());
}

void endStroke(uint64_t owner, bool (*validator)(uint64_t)) {
    if (stepper == nullptr) return;
    const uint32_t start = millis();
    force_limit::endStroke(*stepper, static_cast<uint32_t>(2_mm),
        static_cast<uint32_t>(Config::Driver::maxAcceleration * (1_mm)), owner, validator, [&] {
            vTaskDelay(1);
            return millis() - start < 400 && (validator == nullptr || validator(owner));
        });
}

void restart() {
    restartPending = true;
    yieldAtMs = 0;
    scale = 1.0f;
}

Status status() {
    Status out;
    out.available = available();
    out.percent = force_limit::clampPercent(settings.force);
    const float ceiling = ceilingNow();
    out.ceilingAmps = std::isfinite(ceiling) ? ceiling : 0;
    out.amps = lastAmps.load();
    out.speedScale = speedScale();
    portENTER_CRITICAL(&mux);
    out.yields = limiter.trips();
    out.stale = limiter.stale();
    portEXIT_CRITICAL(&mux);
    return out;
}

}  // namespace forceLimit
