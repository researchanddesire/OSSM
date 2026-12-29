#include "saved_pattern.h"

#include <mutex>
#include <Preferences.h>
#include <nvs.h>

#include "dashboard_save.h"
#include "drawn_pattern.h"
#include "services/communication/nimble.h"
#include "services/communication/pattern_sync.h"
#include "services/motorSafety.h"
#include "services/benchRestart.h"  // BENCH ONLY
#include "services/stepper.h"

namespace streaming {
namespace {
std::mutex savedLock;
SavedPatternCache library;
constexpr char storageNamespace[] = "drawnPattern";
constexpr const char *linkKeys[patternSlotCount] = {"link0", "link1", "link2", "link3"};

// Both mutation entry points are state-machine menu actions. The state
// machine holds its mode-transition lock through the atomic NVS write.
bool stopped() {
    return !(stepper && stepper->isRunning());
}
// Missing/invalid records retain the existing empty/legacy fallback. An I/O
// failure aborts the transaction, so a partial read cannot replace valid NVS.
bool loadRecord(SavedPatternLibrary &record, int retain) {
    nvs_handle_t handle;
    const auto opened = nvs_open(storageNamespace, NVS_READONLY, &handle);
    if (opened == ESP_ERR_NVS_NOT_FOUND) return true; // New namespace.
    if (opened != ESP_OK) return false;
    bool readable = true;
    const bool decoded = record.load(
        [&](const char *key, void *data, size_t size) -> size_t {
            size_t actual = size;
            const auto error = nvs_get_blob(handle, key, data, &actual);
            if (error == ESP_OK) return !data ? actual : (actual == size ? size : 0);
            if (error != ESP_ERR_NVS_NOT_FOUND && error != ESP_ERR_NVS_INVALID_LENGTH) readable = false;
            return false;
        },
        retain);
    nvs_close(handle);
    return decoded && readable;
}
bool writeRecord(const char *key, const void *data, size_t size) {
    return runStoppedMotorStorage([&] {
        Preferences nvs;
        return nvs.begin(storageNamespace, false) && nvs.putBytes(key, data, size) == size;
    });
}

// A record that is missing or cannot be read counts as "never linked": what
// the slot holds is then replaced only with the owner's word.
void readLinks(pattern_link::LinkRecord (&links)[patternSlotCount]) {
    for (auto &link : links) link = {};
    nvs_handle_t handle;
    if (nvs_open(storageNamespace, NVS_READONLY, &handle) != ESP_OK) return;
    for (int slot = 0; slot < patternSlotCount; ++slot) {
        size_t size = sizeof(links[slot]);
        if (nvs_get_blob(handle, linkKeys[slot], &links[slot], &size) != ESP_OK || size != sizeof(links[slot]))
            links[slot] = {};
    }
    nvs_close(handle);
}
bool saveForDashboard(SavedPatternLibrary &record, const SavePattern &event) {
    DashboardSave &asked = *event.dashboard;
    const auto writeLink = [&](const pattern_link::LinkRecord &link) {
        return writeRecord(linkKeys[event.slot], &link, sizeof(link));
    };
    pattern_link::LinkRecord links[patternSlotCount];
    readLinks(links);
    const uint32_t content = record.catalog().slots[event.slot].fingerprint;
    const auto now = pattern_link::linkOf(links[event.slot], content);
    asked.verdict = pattern_link::decide(now, content, asked.revision, asked.over);
    if (asked.verdict != pattern_link::Verdict::Store) return false;
    uint32_t stored = 0;
    const bool saved = record.save(event.slot, event.name, event.nameLength, event.value, writeRecord,
                                   event.modifiers, [&](uint32_t fingerprint) {
                                       stored = fingerprint;
                                       return writeLink(pattern_link::announce(now, content, asked.revision, fingerprint));
                                   });
    // If this one fails, the announcement already says the same.
    if (saved) writeLink(pattern_link::settled(asked.revision, stored));
    return saved;
}
}

void loadSavedPattern() {
    std::lock_guard<std::mutex> lock(savedLock);
    library.access([](auto &record) { return loadRecord(record, SavedPatternLibrary::catalogOnly); },
                   [](const SavedPatternLibrary &) { return true; });
}
bool getSavedPattern(SavedPattern &out, int slot, drawn_pattern::Modifiers *effects) {
    std::lock_guard<std::mutex> lock(savedLock);
    return library.access([&](auto &record) { return loadRecord(record, slot); },
                          [&](const auto &record) { return record.get(out, slot, effects); });
}
bool hasSavedPattern() {
    std::lock_guard<std::mutex> lock(savedLock);
    return library.any();
}
PatternCatalog getPatternCatalog() {
    std::lock_guard<std::mutex> lock(savedLock);
    return library.catalog();
}
PatternCatalog getPatternLinks(pattern_link::LinkRecord (&links)[patternSlotCount]) {
    std::lock_guard<std::mutex> lock(savedLock);
    readLinks(links);
    return library.catalog();
}
void storePatternInMenu(const SavePattern &event) {
    if (!stopped()) return;
    {
        std::lock_guard<std::mutex> lock(savedLock);
        event.written = library.access([&](auto &record) { return loadRecord(record, event.slot); },
                                       [&](SavedPatternLibrary &record) {
                                           if (event.dashboard) return saveForDashboard(record, event);
                                           return record.save(event.slot, event.name, event.nameLength,
                                                              event.value, writeRecord, event.modifiers);
                                       });
    }
    if (event.written) patternSyncSlotsChanged();
}
void selectPatternInMenu(const SelectPattern &event) {
    if (!stopped()) return;
    std::lock_guard<std::mutex> lock(savedLock);
    event.written =
        library.access([](auto &record) { return loadRecord(record, SavedPatternLibrary::catalogOnly); },
                       [&](SavedPatternLibrary &record) { return record.select(event.slot, writeRecord); });
}

void toggleWiredPattern() {
    if (drawnPatternActive()) {
        requestDrawnPatternStop();
        return;
    }
    if (menuIsDue()) return;
    const auto revision = getMotorSafetyStatus().controlRevision;
    if (drawnPatternStartStatus(revision) != PatternStart::Accepted) return;
    SavedPattern value;
    std::unique_ptr<drawn_pattern::Modifiers> effects(new (std::nothrow) drawn_pattern::Modifiers);
    if (effects && (bench_restart::drawing(value) ||  // BENCH ONLY
                    getSavedPattern(value, selectedPatternSlot, effects.get()))) {
        startOwnedDrawnPattern(value.samples, value.length, value.periodMs, revision, true, value.format(), std::move(effects));
    }
}
}  // namespace streaming
