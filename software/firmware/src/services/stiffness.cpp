#include "stiffness.h"

#include <Arduino.h>
#include <esp_log.h>
#include <nvs.h>

#include <atomic>

#include "driveTuning.h"
#include "forceLimit.h"
#include "hat_features.h"
#include "ossmHat.h"
#include "stepper.h"
#include "tasks.h"

namespace stiffness {
namespace {
constexpr const char *tag = "Stiffness";
constexpr const char *storageNamespace = "stiffness";
constexpr const char *storageKey = "pct";
// Bus time is shared with telemetry: a change that failed is not tried again
// for this long, and a session that could not begin waits as long.
constexpr uint32_t retryMs = 2000;
constexpr uint32_t loopMs = 50;
// While a change waits during play, turn-rounds are looked for this often.
constexpr uint32_t turnLoopMs = 4;
constexpr uint32_t writeTimeoutMs = 1500;
constexpr uint32_t sessionTimeoutMs = 1500;
constexpr uint32_t endTimeoutMs = 2000;
// Exists only while play runs at a setting under 100. Its lowest free stack
// is printed when it ends (STIFFNESS,stack): measure before shrinking it.
constexpr uint32_t taskStack = 3584;

std::atomic<int> wanted{defaultPercent};
std::atomic<int> stored{-1};
std::atomic<bool> playing{false};
std::atomic<bool> previewing{false};
std::atomic<bool> turnRounds{true};

// Play runs, or the Stiffness page holds the carriage for a feel test.
bool active() { return playing.load() || previewing.load(); }
std::atomic<bool> taskRunning{false};

portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
Status shared;

template <class Change>
void update(Change change) {
    portENTER_CRITICAL(&statusMux);
    change(shared);
    portEXIT_CRITICAL(&statusMux);
}

int readStored() {
    nvs_handle_t handle;
    if (nvs_open(storageNamespace, NVS_READONLY, &handle) != ESP_OK) return -1;
    uint8_t value = 0;
    const bool read = nvs_get_u8(handle, storageKey, &value) == ESP_OK;
    nvs_close(handle);
    return read && value <= maximumPercent ? value : -1;
}

bool writeStored(int value) {
    nvs_handle_t handle;
    if (nvs_open(storageNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool written = nvs_set_u8(handle, storageKey, static_cast<uint8_t>(value)) == ESP_OK &&
                         nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return written;
}

Gains ownGains() {
    Gains own;
    own.position = driveTuning::original(drive_tuning::positionGainRegister);
    own.speed = driveTuning::original(drive_tuning::speedGainRegister);
    own.integral = driveTuning::original(drive_tuning::speedIntegralRegister);
    return own;
}

void setGain(Gains &gains, uint16_t reg, uint16_t value) {
    switch (reg) {
        case drive_tuning::positionGainRegister: gains.position = value; break;
        case drive_tuning::speedGainRegister: gains.speed = value; break;
        case drive_tuning::speedIntegralRegister: gains.integral = value; break;
        default: break;
    }
}

void ensureTask();

// One play session's worth of work: begin a session when the setting asks
// for something other than the drive's own values, write changes when the
// carriage rests, and end the session when play ends.
void runPlay() {
    RestDetector rest;
    TurnDetector turn;
    live_tune::JumpMeter meter;
    // A turn-round write that jumped past turnTripMm: rest-only until play ends.
    bool turnWritesOff = false;
    float lastLag = NAN;
    uint16_t turnReg = 0, turnFrom = 0, turnTo = 0;
    bool session = false;
    Gains own, applied;
    uint32_t retryAt = 0;
    int failedPercent = -1;

    while (active()) {
        const uint32_t now = millis();
        const int target = wanted.load();
        if (!session) {
            // At the drive's own values there is nothing to do.
            if (target == defaultPercent) break;
            if (static_cast<int32_t>(now - retryAt) < 0 || !driveTuning::available()) {
                update([&](Status &s) { s.pending = true; s.waitingForRest = false; });
                vTaskDelay(pdMS_TO_TICKS(200));
                continue;
            }
            session = driveTuning::beginSession(sessionTimeoutMs, driveTuning::Owner::Stiffness,
                                                sessionMask());
            if (!session) {
                ESP_LOGW(tag, "No tuning session; trying again in %u ms", static_cast<unsigned>(retryMs));
                retryAt = millis() + retryMs;
                continue;
            }
            own = ownGains();
            applied = own;
            failedPercent = -1;
            if (!usable(own)) {
                ESP_LOGE(tag, "The drive's own gains (0x07=%u 0x05=%u 0x06=%u) are not ones to scale from",
                         own.position, own.speed, own.integral);
                update([&](Status &s) { s.failed = true; ++s.failures; });
                break;
            }
            store();
            Serial.printf("STIFFNESS,session,own07=%u,own05=%u,own06=%u\n", own.position, own.speed,
                          own.integral);
            update([&](Status &s) { s.session = true; s.own = own; s.applied = own; });
        }

        if (stepper != nullptr) {
            const int32_t position = stepper->getCurrentPosition();
            rest.sample(position, now);
            turn.sample(position, stepper->isRunning());
        }
        // The jump around a turn-round write, on the Force Limit's lag.
        const float lag = forceLimit::status().lagMm;
        if (std::isfinite(lag) && lag != lastLag) {
            lastLag = lag;
            meter.sample(lag, now);
        }
        if (meter.done()) {
            meter.clearDone();
            const float jump = meter.jumpMm();
            Serial.printf("STIFFNESS,turnwrite,percent=%d,reg=0x%02X,from=%u,to=%u,baseline=%.2f,after=%.2f,jump=%.2f\n",
                          target, static_cast<unsigned>(turnReg), turnFrom, turnTo, meter.baselineMm(),
                          meter.afterMm(), jump);
            if (meter.stops(turnTripMm) && !turnWritesOff) {
                turnWritesOff = true;
                ESP_LOGW(tag, "A turn-round write jumped %.2f mm: changes wait for rest until play ends", jump);
                Serial.printf("STIFFNESS,turnwrites,off,jump=%.2f\n", jump);
            }
        }
        const Gains want = gainsFor(target, own);
        const bool change = want.known() && want != applied && target != failedPercent;
        const bool atRest = rest.atRest();
        const bool turnNow = turn.take();
        // During play a change also goes in one step per turn-round
        // (turnWritesKnownSafe); the page holds the carriage at rest.
        const bool turnsAllowed = playing.load() && turnRounds.load() && turnWritesKnownSafe && !turnWritesOff;
        update([&](Status &s) {
            s.target = want;
            s.pending = change;
            s.waitingForRest = change && !mayWrite(liveWritesKnownSafe, atRest) && !turnsAllowed;
        });
        if (!change || static_cast<int32_t>(now - retryAt) < 0) {
            vTaskDelay(pdMS_TO_TICKS(loopMs));
            continue;
        }
        if (!mayWrite(liveWritesKnownSafe, atRest)) {
            uint16_t reg = 0, value = 0;
            if (!turnsAllowed || !turnNow || meter.measuring() || !turnStep(applied, want, own, reg, value)) {
                vTaskDelay(pdMS_TO_TICKS(turnsAllowed ? turnLoopMs : loopMs));
                continue;
            }
            // One step at this turn-round.
            Gains next = applied;
            setGain(next, reg, value);
            forceLimit::setLagScale(std::fmax(lagScale(applied, own), lagScale(next, own)));
            uint16_t sent = 0;
            const auto result = driveTuning::set(reg, value, &sent, writeTimeoutMs);
            if (result == driveTuning::Result::Applied) {
                turnReg = reg;
                turnFrom = valueOf(applied, reg);
                turnTo = sent;
                setGain(applied, reg, sent);
                meter.wrote(millis());
            } else {
                Serial.printf("STIFFNESS,failed,percent=%d,reg=0x%02X,value=%u,result=%s\n", target,
                              static_cast<unsigned>(reg), static_cast<unsigned>(value), driveTuning::resultName(result));
                failedPercent = target;
                retryAt = millis() + retryMs;
            }
            const float scale = lagScale(applied, own);
            forceLimit::setLagScale(scale);
            forceLimit::setLoopGainShares(gainShare(applied.position, own.position),
                                          gainShare(applied.speed, own.speed));
            const bool done = applied == want;
            if (done) {
                store();
                Serial.printf("STIFFNESS,applied,percent=%d,p07=%u,p05=%u,p06=%u,lagScale=%.2f,at=turns\n", target,
                              applied.position, applied.speed, applied.integral, scale);
            }
            update([&](Status &s) {
                s.applied = applied;
                s.lagScale = scale;
                if (result != driveTuning::Result::Applied) {
                    s.failed = true;
                    ++s.failures;
                } else if (done) {
                    s.failed = false;
                    ++s.changes;
                }
            });
            continue;
        }

        // While the gains move, the hold detection allows for the softer end.
        const float during = std::fmax(lagScale(applied, own), lagScale(want, own));
        forceLimit::setLagScale(during);
        uint16_t order[3];
        const size_t count = writeOrder(applied, want, order);
        bool ok = true;
        for (size_t i = 0; i < count && ok && active(); ++i) {
            uint16_t sent = 0;
            const auto result = driveTuning::set(order[i], valueOf(want, order[i]), &sent, writeTimeoutMs);
            if (result == driveTuning::Result::Applied) {
                setGain(applied, order[i], sent);
            } else {
                ok = false;
                ESP_LOGW(tag, "0x%02X <- %u: %s", static_cast<unsigned>(order[i]),
                         static_cast<unsigned>(valueOf(want, order[i])), driveTuning::resultName(result));
                Serial.printf("STIFFNESS,failed,percent=%d,reg=0x%02X,value=%u,result=%s\n", target,
                              static_cast<unsigned>(order[i]), static_cast<unsigned>(valueOf(want, order[i])),
                              driveTuning::resultName(result));
            }
        }
        const float scale = lagScale(applied, own);
        forceLimit::setLagScale(scale);
        forceLimit::setLoopGainShares(gainShare(applied.position, own.position),
                                      gainShare(applied.speed, own.speed));
        if (ok && applied == want) {
            // A change made during play survives a reset or a power cut.
            store();
            Serial.printf("STIFFNESS,applied,percent=%d,p07=%u,p05=%u,p06=%u,lagScale=%.2f\n", target,
                          applied.position, applied.speed, applied.integral, scale);
            update([&](Status &s) { s.applied = applied; s.failed = false; s.lagScale = scale; ++s.changes; });
        } else {
            // Rejected or unanswered: not asked again until the setting
            // changes, and the bus gets a rest either way.
            if (active()) failedPercent = target;
            retryAt = millis() + retryMs;
            update([&](Status &s) { s.applied = applied; s.failed = true; s.lagScale = scale; ++s.failures; });
        }
    }

    if (session) {
        // The state machine's stop actions have already asked for the
        // drive's own values (driveTuning::restore); wait for them.
        if (!driveTuning::endSession(endTimeoutMs, driveTuning::Owner::Stiffness))
            ESP_LOGE(tag, "The drive's own gains were not confirmed back; homing tries again");
        else
            Serial.printf("STIFFNESS,restored,own07=%u,own05=%u,own06=%u\n", own.position, own.speed,
                          own.integral);
    }
    forceLimit::setLagScale(1.0f);
    forceLimit::setLoopGainShares(1.0f, 1.0f);
    update([&](Status &s) {
        s.session = false;
        s.pending = false;
        s.waitingForRest = false;
        s.applied = s.own;
        s.lagScale = 1;
    });
}

void task(void *) {
    for (;;) {
        runPlay();
        Serial.printf("STIFFNESS,stack,free=%u\n",
                      static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
        taskRunning = false;
        // play() or setPercent() may have come in while this one was ending.
        if (!active() || wanted.load() == defaultPercent || taskRunning.exchange(true)) break;
    }
    vTaskDelete(nullptr);
}

void ensureTask() {
    // The ALT board's HAT is read-only: nothing to write, no task.
    if (!OSSM_HAT_SERIAL_BACKEND) return;
    if (!active() || wanted.load() == defaultPercent) return;
    if (taskRunning.exchange(true)) return;
    if (xTaskCreatePinnedToCore(task, "stiffness", taskStack, nullptr, 1, nullptr,
                                Tasks::operationTaskCore) != pdPASS) {
        taskRunning = false;
        ESP_LOGE(tag, "No task for the Stiffness setting: it is not applied");
        update([](Status &s) { s.failed = true; ++s.failures; });
    }
}
}  // namespace

void begin() {
    const int value = readStored();
    // The stored value itself stays, for an image that offers the setting.
    if (value >= 0) stored = value;
    wanted = startPercent(value, hat_features::image.stiffness);
    update([&](Status &s) { s.percent = wanted.load(); });
}

int percent() { return wanted.load(); }

void setPercent(int value, bool storeNow) {
    if (!hat_features::image.stiffness) return;
    const int clamped = clampPercent(static_cast<float>(value));
    wanted = clamped;
    update([&](Status &s) {
        s.percent = clamped;
        s.failed = false;
    });
    ensureTask();
    // Kept across a restart without waiting for the menu to open again.
    // During play the task stores it once it is applied; with no task
    // (back to 100 before anything was written) it is stored here.
    if (storeNow && (!active() || !taskRunning.load())) store();
}

void store() {
    if (!hat_features::image.stiffness) return;
    const int value = wanted.load();
    if (value == stored.load()) return;
    if (writeStored(value)) stored = value;
    else ESP_LOGW(tag, "The Stiffness setting could not be stored");
}

void play(bool atTurnRounds) {
    turnRounds = atTurnRounds;
    playing = true;
    update([](Status &s) { s.playing = true; });
    ensureTask();
}

void rest() {
    playing = false;
    previewing = false;
    update([](Status &s) {
        s.playing = false;
        s.previewing = false;
    });
}

void preview(bool on) {
    previewing = on;
    update([on](Status &s) { s.previewing = on; });
    ensureTask();
}

bool available() { return driveTuning::available(); }

Status status() {
    portENTER_CRITICAL(&statusMux);
    Status out = shared;
    portEXIT_CRITICAL(&statusMux);
    out.available = driveTuning::available();
    out.percent = wanted.load();
    return out;
}

}  // namespace stiffness
