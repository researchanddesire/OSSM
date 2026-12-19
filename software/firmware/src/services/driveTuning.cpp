#include "driveTuning.h"

#include <Arduino.h>
#include <esp_log.h>
#include <nvs.h>

#include <atomic>

#include "drive_tuning_logic.h"
#include "forceLimit.h"
#include "ossmHat.h"

namespace driveTuning {
namespace {
constexpr const char *tag = "DriveTuning";

#if OSSM_HAT_SERIAL_BACKEND
constexpr const char *recordNamespace = "drvTune";
constexpr const char *recordKey = "orig";

portMUX_TYPE recordMux = portMUX_INITIALIZER_UNLOCKED;
// The drive's own values: from beginSession, or from NVS at boot.
drive_tuning::Record originals;
std::atomic<bool> sessionOn{false};
std::atomic<Owner> sessionBy{Owner::None};
// Opening and closing a session are one step each (two tasks may try).
portMUX_TYPE sessionMux = portMUX_INITIALIZER_UNLOCKED;
// The drive may hold something else than its own values (a write was asked
// for in this boot, or the NVS record says one was before a restart).
std::atomic<bool> restoreOwed{false};

drive_tuning::Record recordSnapshot() {
    portENTER_CRITICAL(&recordMux);
    const auto record = originals;
    portEXIT_CRITICAL(&recordMux);
    return record;
}

bool readStoredRecord(drive_tuning::Record &out) {
    nvs_handle_t handle;
    if (nvs_open(recordNamespace, NVS_READONLY, &handle) != ESP_OK) return false;
    uint8_t bytes[drive_tuning::recordBytes] = {};
    size_t length = sizeof(bytes);
    const bool read = nvs_get_blob(handle, recordKey, bytes, &length) == ESP_OK;
    nvs_close(handle);
    return read && drive_tuning::decode(bytes, length, out);
}

bool writeStoredRecord(const drive_tuning::Record &record) {
    nvs_handle_t handle;
    if (nvs_open(recordNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    bool stored;
    if (record.any()) {
        uint8_t bytes[drive_tuning::recordBytes];
        drive_tuning::encode(record, bytes);
        stored = nvs_set_blob(handle, recordKey, bytes, sizeof(bytes)) == ESP_OK;
    } else {
        const esp_err_t erased = nvs_erase_key(handle, recordKey);
        stored = erased == ESP_OK || erased == ESP_ERR_NVS_NOT_FOUND;
    }
    stored = stored && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return stored;
}

bool fullReadFresh(const OssmHatTuning &tuning, uint32_t now) {
    return tuning.frameAtMs != 0 && static_cast<uint32_t>(now - tuning.frameAtMs) < 3000;
}

// Every register on record reads its original, and nothing is still asked for.
bool allBack(const drive_tuning::Record &record, const OssmHatTuning &tuning) {
    for (size_t i = 0; i < drive_tuning::registerCount; ++i) {
        if (!record.has(i)) continue;
        const auto &entry = tuning.registers[i];
        if (!entry.known || !drive_tuning::holds(entry.reg, entry.value, record.values[i]) || entry.requested)
            return false;
    }
    return true;
}
#endif
}  // namespace

const char *resultName(Result result) {
    switch (result) {
        case Result::Applied: return "applied";
        case Result::Rejected: return "rejected";
        case Result::NoAnswer: return "no answer";
        case Result::NotPossible: return "not possible";
    }
    return "?";
}

#if OSSM_HAT_SERIAL_BACKEND

void begin() {
    drive_tuning::Record record;
    if (!readStoredRecord(record) || !record.any()) return;
    portENTER_CRITICAL(&recordMux);
    originals = record;
    portEXIT_CRITICAL(&recordMux);
    restoreOwed = true;
    ESP_LOGW(tag, "A tuning session was cut short by a restart: the drive's own values go back");
    restore();
}

bool available() {
    if (getOssmHatBusMode() != OssmHatBusMode::StepDir) return false;
    const auto tuning = getOssmHatTuning();
    return tuning.possible && fullReadFresh(tuning, millis());
}

bool sessionActive() { return sessionOn.load(); }

Owner sessionOwner() { return sessionOn.load() ? sessionBy.load() : Owner::None; }

namespace {
// Claims the session for `owner`; false while someone else holds it.
bool claim(Owner owner) {
    portENTER_CRITICAL(&sessionMux);
    const bool free = sessionBy.load() == Owner::None || sessionBy.load() == owner;
    if (free) sessionBy = owner;
    portEXIT_CRITICAL(&sessionMux);
    return free;
}
void unclaim(Owner owner) {
    portENTER_CRITICAL(&sessionMux);
    if (sessionBy.load() == owner) sessionBy = Owner::None;
    portEXIT_CRITICAL(&sessionMux);
}

// beginSession once the owner has the claim.
bool openSession(uint32_t timeoutMs, uint8_t registerMask) {
    const uint32_t start = millis();
    if (getOssmHatBusMode() != OssmHatBusMode::StepDir) return false;
    // Anything left from before goes back first, so the record below holds
    // the drive's own values and not a setting of ours.
    if (restoreOwed.load() && !restoreAndWait(timeoutMs / 2)) return false;
    // The Force Limit's cap too, when 0x18 is to be recorded: at the drive's
    // own value. A session without 0x18 never touches the cap.
    const int capIndex = drive_tuning::indexOf(drive_tuning::outputCapRegister);
    if ((registerMask & (1u << capIndex)) && !forceLimit::releaseDriveCap(timeoutMs / 2))
        return false;
    requestOssmHatDriveConfigRead();
    OssmHatTuning tuning;
    for (;;) {
        tuning = getOssmHatTuning();
        if (tuning.possible && tuning.frameAtMs != 0 &&
            static_cast<int32_t>(tuning.frameAtMs - start) >= 0)
            break;
        if (millis() - start >= timeoutMs) {
            ESP_LOGE(tag, "No full read of the drive's registers: no tuning session");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    drive_tuning::Record record;
    for (size_t i = 0; i < drive_tuning::registerCount; ++i) {
        const auto &entry = tuning.registers[i];
        if (!(registerMask & (1u << i))) continue;
        if (entry.known && drive_tuning::originalUsable(entry.reg, entry.value))
            record.set(i, entry.value);
        else
            ESP_LOGW(tag, "0x%02X reads %u: not one to tune from, left alone",
                     static_cast<unsigned>(entry.reg), static_cast<unsigned>(entry.value));
        ESP_LOGI(tag, "Drive's own 0x%02X = %u", static_cast<unsigned>(entry.reg),
                 static_cast<unsigned>(entry.value));
    }
    if (!record.any()) return false;
    // On record before anything is written: a restart must put them back.
    if (!writeStoredRecord(record)) {
        ESP_LOGE(tag, "The drive's own values could not be stored: no tuning session");
        return false;
    }
    portENTER_CRITICAL(&recordMux);
    originals = record;
    portEXIT_CRITICAL(&recordMux);
    sessionOn = true;
    return true;
}
}  // namespace

bool beginSession(uint32_t timeoutMs, Owner owner, uint8_t registerMask) {
    if (owner == Owner::None || (registerMask & (allRegisters | outputEnableBit)) == 0) return false;
    // Only teach by hand switches the drive's output off.
    if ((registerMask & outputEnableBit) && owner != Owner::Teach) return false;
    if (!claim(owner)) {
        ESP_LOGW(tag, "Another tuning session is open");
        return false;
    }
    // The same owner again: start over from the drive's own values.
    sessionOn = false;
    const bool begun = openSession(timeoutMs, registerMask);
    if (!begun) unclaim(owner);
    return begun;
}

Result set(uint16_t reg, int32_t value, uint16_t *applied, uint32_t timeoutMs) {
    const int index = drive_tuning::indexOf(reg);
    const auto record = recordSnapshot();
    if (index < 0 || !sessionOn.load() || !record.has(index) || !available())
        return Result::NotPossible;
    const uint16_t shaped = drive_tuning::shape(reg, value, record.values[index]);
    if (applied) *applied = shaped;
    restoreOwed = true;
    requestOssmHatTuning(reg, shaped, false);
    const uint32_t start = millis();
    for (;;) {
        const auto entry = getOssmHatTuning().registers[index];
        if (!entry.requested || entry.wanted != shaped || entry.restoring)
            return Result::NoAnswer;  // replaced (a stop put the originals back)
        if (entry.verified) return Result::Applied;
        if (entry.rejected) return Result::Rejected;
        if (millis() - start >= timeoutMs) return Result::NoAnswer;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

bool request(uint16_t reg, int32_t value, uint16_t *applied) {
    const int index = drive_tuning::indexOf(reg);
    const auto record = recordSnapshot();
    if (index < 0 || !sessionOn.load() || !record.has(index) || !available()) return false;
    const uint16_t shaped = drive_tuning::shape(reg, value, record.values[index]);
    if (applied) *applied = shaped;
    restoreOwed = true;
    return requestOssmHatTuning(reg, shaped, false);
}

uint16_t original(uint16_t reg) {
    const int index = drive_tuning::indexOf(reg);
    const auto record = recordSnapshot();
    return index >= 0 && record.has(index) ? record.values[index] : 0;
}

uint16_t current(uint16_t reg) {
    const int index = drive_tuning::indexOf(reg);
    if (index < 0) return 0;
    const auto entry = getOssmHatTuning().registers[index];
    return entry.known ? entry.value : 0;
}

bool followingErrorCounts(int32_t &counts, uint32_t &atMs) {
    OssmHatDriveConfig config;
    if (!readOssmHatDriveConfig(config) || config.continuity == 0) return false;
    counts = drive_tuning::followingErrorCounts(config.frame);
    atMs = config.observedAtMs;
    return true;
}

void restore() {
    if (!restoreOwed.load()) return;
    const auto record = recordSnapshot();
    for (size_t i = 0; i < drive_tuning::registerCount; ++i)
        if (record.has(i))
            requestOssmHatTuning(drive_tuning::registers[i],
                                 drive_tuning::restoreValue(drive_tuning::registers[i], record.values[i]), true);
}

bool restoreAndWait(uint32_t timeoutMs) {
    if (!restoreOwed.load()) return true;
    // No HAT, another master on the bus, or a drive in serial control: this
    // board cannot write there, and never wrote there in this boot.
    if (getOssmHatBusMode() != OssmHatBusMode::StepDir) {
        ESP_LOGW(tag, "The drive's own values cannot be put back on this bus");
        return true;
    }
    restore();
    const uint32_t start = millis();
    uint32_t askedAt = 0;
    const auto record = recordSnapshot();
    for (;;) {
        const auto tuning = getOssmHatTuning();
        if (allBack(record, tuning) && fullReadFresh(tuning, millis())) break;
        if (millis() - start >= timeoutMs) {
            ESP_LOGE(tag, "The drive's own values could not be confirmed back");
            return false;
        }
        if (millis() - askedAt >= 150) {
            requestOssmHatDriveConfigRead();
            askedAt = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    restoreOwed = false;
    // During a session the record stays: the next setting is written
    // without another flash write, and a restart still finds it.
    if (!sessionOn.load() && !writeStoredRecord(drive_tuning::Record{}))
        ESP_LOGW(tag, "The NVS record could not be cleared; the next boot puts the same values back");
    ESP_LOGI(tag, "The drive has its own values back");
    return true;
}

bool endSession(uint32_t timeoutMs, Owner owner) {
    const Owner holder = sessionBy.load();
    if (holder != Owner::None && holder != owner) return false;
    sessionOn = false;
    unclaim(owner);
    // Nothing written since the last restore: only the record is left.
    if (!restoreOwed.load()) {
        if (!writeStoredRecord(drive_tuning::Record{}))
            ESP_LOGW(tag, "The NVS record could not be cleared");
        return true;
    }
    return restoreAndWait(timeoutMs);
}

#else  // The ALT board: read-only HAT, nothing is ever written.

void begin() {}
bool available() { return false; }
bool sessionActive() { return false; }
Owner sessionOwner() { return Owner::None; }
bool beginSession(uint32_t, Owner, uint8_t) { return false; }
Result set(uint16_t, int32_t, uint16_t *applied, uint32_t) {
    if (applied) *applied = 0;
    return Result::NotPossible;
}
bool request(uint16_t, int32_t, uint16_t *applied) {
    if (applied) *applied = 0;
    return false;
}
uint16_t original(uint16_t) { return 0; }
uint16_t current(uint16_t) { return 0; }
bool followingErrorCounts(int32_t &, uint32_t &) { return false; }
void restore() {}
bool restoreAndWait(uint32_t) { return true; }
bool endSession(uint32_t, Owner) { return true; }

#endif

}  // namespace driveTuning
