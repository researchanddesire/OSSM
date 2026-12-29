// Two rules keep the rod at rest after a start, and either is enough
// (ossmRestsAfterRestart()): the start itself, by its reason and by the mode
// that was open (services/restartRest.cpp), and the crash of a version that is
// new here or was sent back (services/newVersion.cpp). Here both files and
// services/restAgain.cpp run together as they are in the firmware, on an OSSM
// on which nobody can press.

#include <Arduino.h>
#undef abs
#undef min
#undef max
#undef round

#include <unity.h>

#include <cstring>
#include <string>
#include <vector>

#include "esp_ota_ops.h"
#include "esp_system.h"
#include "nvs.h"

// What the files ask of the clock, the state machine and the motor.
namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
struct Machine {
    const char *state = "idle";
    struct Name {
        const char *text;
        const char *c_str() const { return text; }
    };
    template <class Visit> void visit_current_states(Visit visit) { visit(Name{state}); }
} machine, *stateMachine = &machine;
struct Motor {
    bool runs = false;
    bool isRunning() const { return runs; }
} motor, *stepper = &motor;
}  // namespace

struct OSSM {
    static void writeStateName(String &output) { output = machine.state; }
};

#define OSSM_VERSION_H
#define VERSION "1.0.1"
#define OSSM_SOFTWARE_OSSM_H
#define OSSM_STATE_STATE_H
#define SOFTWARE_STEPPER_H
#define millis simulatedMillis
#include "../../src/services/restAgain.cpp"
#include "../../src/services/restartRest.cpp"
#include "../../src/services/newVersion.cpp"
#undef millis

bool runStoppedMotorStorage(MotorHomingAction action, void *context) {
    return !motor.runs && action(context);
}

namespace {

constexpr uint64_t kOld = 0x1111;
constexpr uint64_t kNew = 0x2222;

// How a run ends.
enum class End {
    CrashBefore,  // before the first point of a new version
    CutBefore,    // the power goes
    DipBefore,    // the supply dips
    DipBeforeHome,  // the radios have started, the rod has not moved yet
    CrashSoon,      // in the first ten seconds of the page or the menu
    CutSoon,
    DipSoon,
    AskedSoon,  // a restart from a remote or an app
    CrashLate,  // after them
    CutLate,
    AskedLate,
    CrashInMode,  // in a mode, or on the page when there was no home
    CutInMode,
    Settles,  // two quiet minutes, then the power goes
};
constexpr End kEnds[] = {End::CrashBefore, End::CutBefore, End::DipBefore, End::DipBeforeHome,
                         End::CrashSoon,   End::CutSoon,   End::DipSoon,   End::AskedSoon,
                         End::CrashLate,   End::CutLate,   End::AskedLate, End::CrashInMode,
                         End::CutInMode,   End::Settles};
constexpr int kEndCount = sizeof(kEnds) / sizeof(kEnds[0]);
const char *const kNames[] = {"crash at once", "cut at once", "dip at once",     "dip before the home",
                              "crash",         "cut",         "dip",             "asked",
                              "late crash",    "late cut",    "asked late",      "crash in a mode",
                              "cut in a mode", "settles"};

bool crashes(End end) {
    return end == End::CrashBefore || end == End::CrashSoon || end == End::CrashLate ||
           end == End::CrashInMode;
}
bool comesThrough(End end) {
    return end != End::CrashBefore && end != End::CutBefore && end != End::DipBefore;
}
bool isSoon(End end) {
    return end == End::DipBeforeHome || end == End::CrashSoon || end == End::CutSoon ||
           end == End::DipSoon || end == End::AskedSoon;
}
bool inMode(End end) { return end == End::CrashInMode || end == End::CutInMode; }
esp_reset_reason_t reasonAfter(End end) {
    if (crashes(end)) return ESP_RST_PANIC;
    switch (end) {
        case End::DipBefore:
        case End::DipBeforeHome:
        case End::DipSoon: return ESP_RST_BROWNOUT;
        case End::AskedSoon:
        case End::AskedLate: return ESP_RST_SW;
        default: return ESP_RST_POWERON;
    }
}

struct Restart {};

struct Device {
    uint64_t slots[2] = {kOld, 0};
    int active = 0;  // it runs
    int next = 0;    // it starts next
    // The version before may be one without these files. The worst case: it
    // homes at every start.
    bool oldKnows = true;
    uint64_t hashed = 0;  // the image whose checksum is stored
    esp_reset_reason_t reason = ESP_RST_POWERON;
    bool homed = false;
} device;

uint64_t running() { return device.slots[device.next]; }

VersionTrial::Note trialNote() {
    VersionTrial::Note note;
    const auto entry = flash::stored.find("trial");
    if (entry != flash::stored.end()) std::memcpy(&note, entry->second.data(), sizeof(note));
    return note;
}

void stay(const char *state, uint32_t forMs, bool runs = false) {
    machine.state = state;
    motor.runs = runs;
    // The button task looks every 25 ms, the files every 500 ms.
    for (uint32_t passed = 0; passed < forMs; passed += 250) {
        nowMs += 250;
        restartRest::tick();
        newVersion::tick();
    }
}

// main.cpp's setup(), then what follows until the run ends.
void run(End end) {
    nowMs = 0;
    machine.state = "idle";
    motor.runs = false;
    restAgain::begin();
    newVersion::begin();
    if (!comesThrough(end)) return;
    const uint64_t program = device.slots[device.active];
    const bool rests = restartRest::begin(device.hashed == program) || newVersion::rests();
    if (rests) restAgain::rest();
    device.hashed = program;
    newVersion::reached();
    stay("idle", 750);
    if (rests) {
        stay("menu.restarted", isSoon(end) ? 9000 : 12000);
        if (end == End::Settles) nowMs = 130000;
        return stay("menu.restarted", end == End::Settles ? 1000 : 0);
    }
    if (end == End::DipBeforeHome) return;
    restartRest::rodMayMove();
    device.homed = true;
    stay("homing.forward", 1000, true);
    restartRest::homed();
    newVersion::homed();
    restAgain::homed();
    if (newVersion::undone() != nullptr) newVersion::undoneShown();
    stay("menu.idle", isSoon(end) ? 2000 : 12000);
    if (inMode(end)) {
        restartRest::modeStarts();
        stay("strokeEngine.idle", 1000, true);
    }
    if (end != End::Settles) return;
    nowMs = 130000;
    stay("menu.idle", 1000);
}

// One start, until its run ends. False when it went to the other program.
bool start(End end) {
    device.homed = false;
    device.active = device.next;
    // A power cut takes what stands in memory.
    if (device.reason == ESP_RST_POWERON) restAgain::word = restartRest::sinceSwitchedOn = 0xA5A5A5A5;
    if (device.slots[device.active] == kOld && !device.oldKnows) {
        device.homed = comesThrough(end);
        device.reason = reasonAfter(end);
        return true;
    }
    try {
        run(end);
        device.reason = reasonAfter(end);
    } catch (Restart) {
        device.reason = ESP_RST_SW;
        TEST_ASSERT_NOT_EQUAL(device.active, device.next);
        return false;
    }
    return true;
}

void install(uint64_t program) {
    device.slots[1 - device.active] = program;
    device.next = 1 - device.active;
    device.reason = ESP_RST_SW;
}

// An OSSM that ran the old version for long, then a new one.
void settledDevice() {
    flash::stored.clear();
    device = Device();
    start(End::Settles);
    start(End::CutLate);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kOld, trialNote().settled);
    install(kNew);
}

// The version before knows nothing of all this.
void olderDevice() {
    flash::stored.clear();
    device = Device();
    device.oldKnows = false;
    start(End::CutLate);
    install(kNew);
}

std::string nameOf(const std::vector<End> &ends) {
    std::string names;
    for (const End end : ends)
        names += std::string(names.empty() ? "" : ", ") + kNames[static_cast<int>(end)];
    return names;
}

template <typename Play> void everyOrder(int length, Play play) {
    int all = 1;
    for (int i = 0; i < length; ++i) all *= kEndCount;
    std::vector<End> ends(length);
    for (int number = 0; number < all; ++number) {
        int rest = number;
        for (int i = 0; i < length; ++i, rest /= kEndCount) ends[i] = kEnds[rest % kEndCount];
        play(ends);
    }
}

// The page is left up for more than ten seconds, then the OSSM is switched off
// and on. How often, until it homes again?
int switchedOnUntilItHomes(End end) {
    int times = 0;
    for (int starts = 0; starts < 40; ++starts) {
        // Somebody who sees it crash again and again switches it off.
        if (starts % 5 == 0) device.reason = ESP_RST_POWERON;
        if (device.reason == ESP_RST_POWERON) ++times;
        while (!start(running() == kNew ? end : End::CutLate)) {}
        if (device.homed) return times;
    }
    return 99;
}

// A start that stays with the new version and rests.
void restsWithTheNewOne(End end, const char *why) {
    TEST_ASSERT_TRUE_MESSAGE(start(end), why);
    TEST_ASSERT_FALSE_MESSAGE(device.homed, why);
    TEST_ASSERT_EQUAL_UINT64_MESSAGE(kNew, running(), why);
}

}  // namespace

esp_reset_reason_t esp_reset_reason() { return device.reason; }
void esp_restart() { throw Restart(); }
const esp_partition_t *esp_ota_get_next_update_partition(const esp_partition_t *) {
    static esp_partition_t other;
    other.slot = 1 - device.active;
    return &other;
}
const esp_app_desc_t *esp_ota_get_app_description() {
    static esp_app_desc_t description;
    std::memcpy(description.app_elf_sha256, &device.slots[device.active], 8);
    return &description;
}
esp_err_t esp_ota_get_partition_description(const esp_partition_t *partition, esp_app_desc_t *description) {
    if (device.slots[partition->slot] == 0) return -1;
    std::memcpy(description->app_elf_sha256, &device.slots[partition->slot], 8);
    return ESP_OK;
}
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *partition) {
    if (device.slots[partition->slot] == 0) return -1;
    device.next = partition->slot;
    return ESP_OK;
}
esp_err_t esp_ota_mark_app_valid_cancel_rollback() { return ESP_OK; }

void setUp() {}
void tearDown() {}

// Every order of five runs of a new version. A start homes exactly when
// somebody switched the OSSM on or asked for it, no rest was cut short, no mode
// was cut off, and no version has crashed or was sent back since somebody could
// see the page.
void test_a_start_homes_only_when_nothing_is_left_unseen() {
    everyOrder(5, [](const std::vector<End> &ends) {
        settledDevice();
        bool byStart = false;    // restartRest has something nobody has seen
        bool byVersion = false;  // newVersion has
        bool rested = false, still = false;
        for (const End end : ends) {
            // The crashes of a version that has settled are not its business.
            const auto keepsCrashes = [] {
                constexpr uint8_t givenUp = 4;
                return trialNote().settled != running() || trialNote().step == givenUp;
            };
            if (device.reason == ESP_RST_POWERON) still = false;
            bool asked = device.reason == ESP_RST_SW;
            const bool switchedOn =
                device.reason == ESP_RST_POWERON || (device.reason == ESP_RST_BROWNOUT && still);
            // newVersion notes the rest it comes out of right away.
            if (asked && rested && keepsCrashes()) byVersion = true;
            if (!start(end)) {
                asked = byVersion = true;
                rested = false;
                start(end);
            }
            if (!comesThrough(end)) {
                byVersion = byVersion || (keepsCrashes() && crashes(end));
                continue;
            }
            byStart = asked ? rested : byStart || !switchedOn;
            const bool rests = byStart || byVersion;
            TEST_ASSERT_EQUAL_MESSAGE(!rests && end != End::DipBeforeHome, device.homed, nameOf(ends).c_str());
            still = switchedOn && !byStart && !device.homed;
            rested = rests;
            if (!isSoon(end) || !rests) byStart = byVersion = false;
            if (device.homed && inMode(end)) byStart = true;
            if (keepsCrashes() && crashes(end)) byVersion = true;
        }
    });
}

// Any order of runs, then a new version that ends every run in the same way,
// until the OSSM homes: within two switchings off and on.
void test_nobody_ever_presses() {
    for (const End later : {End::CutLate, End::CrashBefore, End::CrashSoon, End::CrashLate,
                            End::CrashInMode, End::CutInMode}) {
        everyOrder(4, [&](const std::vector<End> &ends) {
            settledDevice();
            for (const End end : ends) start(end);
            // One that has settled is not sent back any more.
            if (trialNote().settled == kNew && crashes(later)) return;
            for (int i = 0; i < 4; ++i)
                TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(2, switchedOnUntilItHomes(later), nameOf(ends).c_str());
        });
    }
}

// The version before may home at every start. So the new one waits for a start
// that somebody asks for. When its page was never up for long, that is the
// second one, or the first one after a fourth crash that the chip has named: a
// version that can't keep the page up would stay for good.
void test_a_crash_in_a_mode_and_on_every_page_before_an_unknown_version() {
    for (const int crashes : {3, 4, 10}) {
        olderDevice();
        TEST_ASSERT_TRUE(start(End::CrashInMode));
        TEST_ASSERT_TRUE_MESSAGE(device.homed, "the new version homes, and a mode opens");
        for (int i = 0; i < crashes; ++i) restsWithTheNewOne(End::CrashSoon, "five seconds into the page");
        device.reason = ESP_RST_POWERON;
        if (crashes == 3) {
            restsWithTheNewOne(End::CrashSoon, "switched off and on once");
            restsWithTheNewOne(End::CrashSoon, "it crashed on that page too");
            device.reason = ESP_RST_POWERON;
        }
        TEST_ASSERT_FALSE_MESSAGE(start(End::CrashSoon), "switched off and on: the version before");
        TEST_ASSERT_FALSE(device.homed);
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
    }
}

// The mode that was cut off is only in restartRest's note.
void test_a_mode_that_was_cut_off_keeps_an_unknown_version_waiting() {
    olderDevice();
    TEST_ASSERT_TRUE(start(End::CutInMode));
    for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(start(End::CutBefore));
    TEST_ASSERT_EQUAL_UINT8(0, trialNote().crashed);
    restsWithTheNewOne(End::CutLate, "the fourth switching on shows the page");
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "the next one goes back");
    // Without the mode it goes back at once.
    olderDevice();
    for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(start(End::CutBefore));
    TEST_ASSERT_FALSE(start(End::CutLate));
}

// A dip there counts as a failed start like a pulled plug, but nobody asked for
// the start after it.
void test_a_dip_before_the_first_point_as_the_third_failed_start() {
    olderDevice();
    for (const End end : {End::CutBefore, End::CutBefore, End::DipBefore}) TEST_ASSERT_TRUE(start(end));
    TEST_ASSERT_EQUAL(ESP_RST_BROWNOUT, device.reason);
    restsWithTheNewOne(End::CutLate, "an unknown version waits");
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "until somebody switches the OSSM on");

    settledDevice();
    for (const End end : {End::CutBefore, End::CutBefore, End::DipBefore}) TEST_ASSERT_TRUE(start(end));
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "the one that settled last comes back at once");
    TEST_ASSERT_EQUAL_UINT64(kOld, running());
    TEST_ASSERT_TRUE(start(End::CutLate));
    TEST_ASSERT_FALSE_MESSAGE(device.homed, "and rests");
    TEST_ASSERT_TRUE(start(End::CutLate));
    TEST_ASSERT_TRUE(device.homed);
}

// A weak supply doesn't cost a new version its place, and doesn't make it rest.
void test_dips_before_the_home_of_a_new_version() {
    settledDevice();
    device.reason = ESP_RST_POWERON;
    for (int i = 0; i < 30; ++i) {
        TEST_ASSERT_TRUE(start(End::DipBeforeHome));
        TEST_ASSERT_FALSE(newVersion::rests() || restartRest::waitsForPress());
    }
    TEST_ASSERT_TRUE(start(End::Settles));
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kNew, trialNote().settled);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_start_homes_only_when_nothing_is_left_unseen);
    RUN_TEST(test_nobody_ever_presses);
    RUN_TEST(test_a_crash_in_a_mode_and_on_every_page_before_an_unknown_version);
    RUN_TEST(test_a_mode_that_was_cut_off_keeps_an_unknown_version_waiting);
    RUN_TEST(test_a_dip_before_the_first_point_as_the_third_failed_start);
    RUN_TEST(test_dips_before_the_home_of_a_new_version);
    return UNITY_END();
}
