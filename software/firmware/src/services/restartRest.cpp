#include "restartRest.h"

#include <Arduino.h>
#include <esp_attr.h>
#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <nvs.h>

#include <atomic>
#include <mutex>

#include "ossm/state/state.h"
#include "restart_rest_logic.h"
#include "services/restAgain.h"
#include "services/stepper.h"

static_assert(static_cast<int>(ESP_RST_UNKNOWN) == restart_rest::Unknown &&
                  static_cast<int>(ESP_RST_POWERON) == restart_rest::PowerOn &&
                  static_cast<int>(ESP_RST_EXT) == restart_rest::External &&
                  static_cast<int>(ESP_RST_SW) == restart_rest::Software &&
                  static_cast<int>(ESP_RST_PANIC) == restart_rest::Panic &&
                  static_cast<int>(ESP_RST_INT_WDT) == restart_rest::InterruptWatchdog &&
                  static_cast<int>(ESP_RST_TASK_WDT) == restart_rest::TaskWatchdog &&
                  static_cast<int>(ESP_RST_WDT) == restart_rest::OtherWatchdog &&
                  static_cast<int>(ESP_RST_DEEPSLEEP) == restart_rest::DeepSleep &&
                  static_cast<int>(ESP_RST_BROWNOUT) == restart_rest::Brownout &&
                  static_cast<int>(ESP_RST_SDIO) == restart_rest::Sdio,
              "restart_rest::Reason has to match esp_reset_reason_t");

namespace restartRest {
namespace {
constexpr char tag[] = "RESTART";
constexpr char storageNamespace[] = "restartRest";
constexpr char storageKey[] = "modeOpen";
constexpr uint32_t lookEveryMs = 500;

// From a start that counts as switched on until the rod may move. A dip in the
// supply leaves this memory alone; after a power cut it holds anything.
constexpr uint32_t rodIsStill = 0x5354494C;  // "STIL"
RTC_NOINIT_ATTR uint32_t sinceSwitchedOn;

std::atomic<bool> resting{false};
// What flash holds.
std::atomic<bool> inFlash{false};
// One writer at a time: a mode that starts while the last one is being
// forgotten is noted again.
std::mutex noteMutex;

int resetReason() {
    const int reason = static_cast<int>(esp_reset_reason());
#if CONFIG_IDF_TARGET_ESP32S3
    // The chip of the OSSM ALT has USB of its own. It names a reset from
    // there, ESP-IDF 4.4 doesn't.
    if (reason == ESP_RST_UNKNOWN) {
        const auto named = esp_rom_get_reset_reason(0);
        if (named == RESET_REASON_CORE_USB_UART) return restart_rest::Usb;
        if (named == RESET_REASON_CORE_USB_JTAG) return restart_rest::Jtag;
    }
#endif
    return reason;
}

bool readNote() {
    nvs_handle_t handle;
    if (nvs_open(storageNamespace, NVS_READONLY, &handle) != ESP_OK) return false;
    uint8_t value = 0;
    const bool open = nvs_get_u8(handle, storageKey, &value) == ESP_OK && value != 0;
    nvs_close(handle);
    return open;
}

// Whether the next start has to rest. The caller holds noteMutex, and the rod
// rests. Forgetting erases the entry: that needs no free space, as another
// value would, so a full storage can't keep an OSSM without a button at rest.
void note(bool rests) {
    if (inFlash.load() == rests) return;
    nvs_handle_t handle;
    bool written = nvs_open(storageNamespace, NVS_READWRITE, &handle) == ESP_OK;
    if (written) {
        written = (rests ? nvs_set_u8(handle, storageKey, 1)
                         : nvs_erase_key(handle, storageKey)) == ESP_OK &&
                  nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
    }
    if (written) inFlash = rests;
    else ESP_LOGW(tag, "Could not note that the next start %s", rests ? "rests" : "homes");
}

const char *stateName() {
    const char *name = "idle";
    if (stateMachine != nullptr)
        stateMachine->visit_current_states([&name](auto state) { name = state.c_str(); });
    return name;
}
}  // namespace

bool begin(bool imageKnown) {
    std::lock_guard<std::mutex> lock(noteMutex);
    inFlash = readNote();
    restart_rest::Start start;
    start.reason = resetReason();
    start.modeWasOpen = inFlash.load();
    start.rested = restAgain::rested();
    start.beforeItsHome = sinceSwitchedOn == rodIsStill;
    start.newImage = !imageKnown;
#ifdef AJ_DEVELOPMENT_HARDWARE
    // A board without a motor doesn't home at start-up.
    const bool rests = false;
#else
    const bool rests = restart_rest::rests(start);
#endif
    resting = rests;
    sinceSwitchedOn = !rests && restart_rest::switchedOn(start) ? rodIsStill : 0;
    ESP_LOGW(tag, "%s: reset reason %d, mode open %d, new image %d, rested %d, before its home %d",
             rests ? "Resting until the button is pressed" : "Homing at once", start.reason,
             start.modeWasOpen, start.newImage, start.rested, start.beforeItsHome);
    // Nothing moves yet. The chip names a crash to this start only: noted, it
    // outlasts a power cut until the page has been up for a while (tick()). A
    // start that homes has nothing left to remember.
    note(rests);
    return rests;
}

bool noted() { return readNote(); }

void rodMayMove() { sinceSwitchedOn = 0; }

bool waitsForPress() { return resting.load(); }

void homed() { resting = false; }

void modeStarts() {
    std::lock_guard<std::mutex> lock(noteMutex);
    note(true);
}

void tick() {
    static uint32_t lookedAt = 0;
    static uint32_t pageSince = 0;
    static bool onPage = false;
    if (!inFlash.load()) return;
    const uint32_t now = millis();
    if (now - lookedAt < lookEveryMs) return;
    lookedAt = now;

    // The state is read under the lock: a mode that starts now waits for it
    // and is noted afterwards.
    std::lock_guard<std::mutex> lock(noteMutex);
    const char *state = stateName();
    const bool page = restart_rest::startsWith(state, "menu.restarted");
    if (page && !onPage) pageSince = now;
    onPage = page;
    if (page ? now - pageSince < restart_rest::pageForgetsAfterMs
             : !restart_rest::modeIsOver(state))
        return;
    if (stepper != nullptr && stepper->isRunning()) return;
    note(false);
}

}  // namespace restartRest
