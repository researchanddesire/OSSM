#include "forceLimit.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <esp_timer.h>

#include "constants/Config.h"
#include "force_gauge_logic.h"
#include "force_limit_logic.h"
#include "ossm/state/settings.h"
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
esp_timer_handle_t timer = nullptr;
// The force gauge's level. Only the reading timer touches the meter;
// everyone else reads gaugeAmps.
force_gauge::Meter gauge;
std::atomic<float> gaugeAmps{0.0f};

struct Reading {
    uint32_t sequence = 0;
    float amps = NAN;
};

bool readHat(Reading &out) {
#if OSSM_HAT_CLASSIC_DRIVER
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

// One reading every 5 ms, from the shared esp_timer task: no task or stack of
// its own, because internal RAM is what this firmware runs short of. Nothing
// here blocks or allocates.
void watch(void *) {
    if (!motor::hasHat()) {
        scale = 1.0f;
        yieldAtMs = 0;
        gauge.reset();
        gaugeAmps = 0.0f;
        return;
    }
    const float ceiling = ceilingNow();
    const uint32_t now = millis();
    Reading reading;
    const bool fresh = readHat(reading);
    gaugeAmps = gauge.update(fresh ? reading.amps : NAN, now);
    bool yield = false;
    portENTER_CRITICAL(&mux);
    if (restartPending.exchange(false)) limiter.reset();
    if (fresh) yield = limiter.sample(reading.sequence, now, reading.amps, ceiling);
    limiter.tick(now, ceiling);
    const float next = limiter.speedScale();
    portEXIT_CRITICAL(&mux);
    scale = next;
    if (fresh) lastAmps = reading.amps;
    // The mode that owns the motor takes the yield from its own task.
    if (yield) yieldAtMs = now ? now : 1;
}

}  // namespace

void begin() {
    // Created at boot, while the heap is still unfragmented: a small block
    // allocated later can split the large one that TLS and the pairing
    // worker need. It only runs once a HAT answers.
    if (timer != nullptr) return;
    esp_timer_create_args_t arguments = {};
    arguments.callback = watch;
    arguments.dispatch_method = ESP_TIMER_TASK;
    arguments.name = "forceLimit";
    if (esp_timer_create(&arguments, &timer) != ESP_OK) {
        timer = nullptr;
        ESP_LOGE("ForceLimit", "Could not create the force limit timer");
    }
}

bool available() {
    if (timer == nullptr || !motor::hasHat()) return false;
    // The readings start the first time a HAT answers, so a machine without
    // one never runs the timer.
    if (!started.exchange(true) && esp_timer_start_periodic(timer, 5000) != ESP_OK) {
        started = false;
        ESP_LOGE("ForceLimit", "Could not start the force limit readings");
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
    force_limit::endStroke(*stepper,
        static_cast<uint32_t>(Config::Driver::maxAcceleration * (1_mm)), owner, validator, [&] {
            vTaskDelay(1);
            return millis() - start < 400 && (validator == nullptr || validator(owner));
        });
}

int loadPercent() {
    if (!available()) return 0;
    return force_gauge::percent(gaugeAmps.load(), Config::Hat::forceLimitMinimumAmps,
                                Config::Hat::forceLimitMaximumAmps);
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
    out.trims = limiter.trims();
    out.stale = limiter.stale();
    portEXIT_CRITICAL(&mux);
    return out;
}

}  // namespace forceLimit
