#include "newVersion.h"

#include <Arduino.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs.h>

#include <atomic>
#include <cstring>

#include "VersionTrial.h"
#include "constants/Version.h"
#include "ossm/OSSM.h"
#include "services/bench_starts.h"
#include "services/communication/remote_request.h"
#include "services/motorSafety.h"
#include "services/restAgain.h"
#include "services/stepper.h"

namespace newVersion {
namespace {
constexpr char tag[] = "NEW_VERSION";
constexpr char storageNamespace[] = "newVersion";
constexpr char storageKey[] = "trial";
constexpr uint32_t lookEveryMs = 500;

// begin() and reached() run in setup(), before any other task asks. After
// that the note changes in the button task, and in the install task while the
// state is update.installing, where the button task leaves it alone.
VersionTrial trial;
std::atomic<bool> resting{false};
std::atomic<bool> showsUndone{false};
std::atomic<bool> countsShown{false};
// The page about a crash: since when it has been up (tick()).
uint32_t lookedAt = 0;
uint32_t pageSince = 0;
bool onPage = false;

VersionTrial::Note load() {
    VersionTrial::Note note;
    nvs_handle_t handle;
    if (nvs_open(storageNamespace, NVS_READONLY, &handle) != ESP_OK) return note;
    size_t size = sizeof(note);
    if (nvs_get_blob(handle, storageKey, &note, &size) != ESP_OK || size != sizeof(note))
        note = VersionTrial::Note();
    nvs_close(handle);
    return note;
}

// A note that can't be written is erased, which takes no room: an old one
// would count starts that did not fail. True when it is in flash.
bool store() {
    const int64_t began = esp_timer_get_time();
    nvs_handle_t handle;
    esp_err_t error = nvs_open(storageNamespace, NVS_READWRITE, &handle);
    if (error == ESP_OK) {
        error = nvs_set_blob(handle, storageKey, &trial.note(), sizeof(trial.note()));
        if (error == ESP_OK) error = nvs_commit(handle);
        if (error != ESP_OK) {
            nvs_erase_key(handle, storageKey);
            nvs_commit(handle);
        }
        nvs_close(handle);
    }
    benchStored(uint32_t(esp_timer_get_time() - began));
    if (error != ESP_OK) ESP_LOGW(tag, "Could not store the note: %s", esp_err_to_name(error));
    return error == ESP_OK;
}

uint64_t programId(const esp_app_desc_t &description) {
    uint64_t id;
    std::memcpy(&id, description.app_elf_sha256, sizeof(id));
    return id;
}

bool lastRunCrashed() {
    switch (esp_reset_reason()) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
            return true;
        default:
            return false;
    }
}

// Switched on, or a restart that somebody asked for. A dip in the supply is
// neither.
bool askedFor() {
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:
        case ESP_RST_EXT:
        case ESP_RST_SW:
            return true;
        default:
            return false;
    }
}
}  // namespace

void begin() {
    trial = VersionTrial(load());
    countsShown = false;
    onPage = false;
    lookedAt = 0;
    const esp_partition_t *other = esp_ota_get_next_update_partition(nullptr);
    esp_app_desc_t description;
    VersionTrial::Start start;
    start.program = programId(*esp_ota_get_app_description());
    if (other != nullptr && esp_ota_get_partition_description(other, &description) == ESP_OK)
        start.other = programId(description);
    start.version = VERSION;
    start.crashed = lastRunCrashed();
    start.cutCounts = true;
    start.asked = askedFor();
    start.rested = restAgain::rested();

    const VersionTrial::Act act = trial.begin(start);
    if (act == VersionTrial::Act::GoBack) {
        const VersionTrial here = trial;
        trial.gaveUp();
        if (!store()) {
            // The version before would not know why it starts.
            trial = here;
        } else if (other != nullptr && benchSwitch(other)) {
            // That has checked the whole program there. It has run here
            // before: no boot loader needs to try it out.
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGW(tag, "%s failed %d starts: back to the version before", VERSION,
                     VersionTrial::kStarts);
            esp_restart();
        } else {
            ESP_LOGW(tag, "The version before %s can't start any more", VERSION);
            trial = here;
            trial.stays();
        }
    }
    if (act != VersionTrial::Act::Nothing) store();
    resting = trial.hasCrashed() || start.rested;
    showsUndone = trial.undone() != nullptr;
    if (trial.onTrial())
        ESP_LOGW(tag, "%s is new here: %d failed starts%s%s", VERSION, trial.note().failed,
                 trial.hasWayBack() ? "" : ", no version to go back to",
                 resting ? ", resting until the button is pressed" : "");
    else if (trial.undone() != nullptr)
        ESP_LOGW(tag, "%s was sent back%s", trial.undone(),
                 resting ? ": resting until the button is pressed" : "");
}

void reached() {
    if (trial.reached()) store();
}

void settle() {
    if (!trial.settled()) return;
    store();
    ESP_LOGW(tag, "%s has settled", VERSION);
}

void tick() {
    const uint32_t now = millis();
    // Not while it rests: the home may be what it crashes in.
    const bool settles = now >= VersionTrial::kSettledMs && trial.onTrial() && !resting;
    if (!settles && !trial.hasCrashed() && !countsShown) return;
    if (now - lookedAt < lookEveryMs) return;
    lookedAt = now;
    String state;
    OSSM::writeStateName(state);
    const bool page = remote_request::startsWith(state.c_str(), "menu.restarted");
    if (page && !onPage) pageSince = now;
    onPage = page;
    if (remote_request::isInUse(state.c_str())) return;
    if (settles && runStoppedMotorStorage([] {
            settle();
            return true;
        }))
        return;
    // No look at the motor's own feedback: with its power off, or a board that
    // doesn't answer, the page has to count as seen all the same.
    if (stepper != nullptr && stepper->isRunning()) return;
    bool changed = countsShown.exchange(false) && trial.shown();
    if (!resting || (page && now - pageSince >= VersionTrial::kCrashSeenMs))
        changed = trial.crashSeen() || changed;
    if (changed) store();
}

bool rests() { return resting.load(); }
void homed() { resting = false; }

const char *undone() { return showsUndone.load() ? trial.undone() : nullptr; }
void undoneShown() {
    showsUndone = false;
    countsShown = true;
}
void undoneRead() {
    if (trial.read()) store();
}

}  // namespace newVersion
