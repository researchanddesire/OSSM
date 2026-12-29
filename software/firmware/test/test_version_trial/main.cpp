// Whether a new version stays or the one before it comes back, over many
// starts (docs/firmware-updates.md): services/newVersion.cpp and
// services/restAgain.cpp as they are in the firmware, on a device of the
// test's own with two program slots, a boot loader, a clock, a state machine
// and a storage that can be full or cut off (researchanddesire/rad-app#4115).

#include <Arduino.h>
#undef abs
#undef min
#undef max
#undef round

#include <unity.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "esp_ota_ops.h"
#include "esp_system.h"
#include "nvs.h"

// What services/newVersion.cpp asks of the clock, the state machine and the
// motor.
namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
const char *state = "idle";

struct Motor {
    bool runs = false;
    bool isRunning() const { return runs; }
} motor, *stepper = &motor;
}  // namespace

struct OSSM {
    static void writeStateName(String &output) { output = state; }
};

// The other reason to rest has a test of its own, and one for both together
// (test_both_rests).
#include "services/restartRest.h"
bool restartRest::noted() { return false; }
bool restartRest::waitsForPress() { return false; }

const char *versionName();
#define OSSM_VERSION_H
#define VERSION versionName()
#define OSSM_SOFTWARE_OSSM_H
#define SOFTWARE_STEPPER_H
#define millis simulatedMillis
#include "../../src/services/restAgain.cpp"
#include "../../src/services/newVersion.cpp"
#undef millis

bool runStoppedMotorStorage(MotorHomingAction action, void *context) {
    return !motor.runs && action(context);
}

namespace {

using Act = VersionTrial::Act;

constexpr uint64_t kOld = 0x1111;
constexpr uint64_t kNew = 0x2222;
constexpr uint64_t kNext = 0x3333;
constexpr uint64_t kThird = 0x4444;

// How a run ends. Nobody presses the button unless Device::pressed says so.
enum class End {
    CrashBefore,  // before reached()
    CutBefore,    // the power goes, or somebody resets it
    CrashSoon,    // between the two points, in the first ten seconds of a page
    DipSoon,
    CutSoon,
    AskedSoon,  // a restart from a remote or an app, whichever command it was
    CrashLate,  // once a page has been up for ten seconds
    CutLate,
    AskedLate,
    Settles,  // it would come to settled(), then the power goes
};
constexpr End kEnds[] = {End::CrashBefore, End::CutBefore, End::CrashSoon, End::DipSoon,
                         End::CutSoon,     End::AskedSoon, End::CrashLate, End::CutLate,
                         End::AskedLate,   End::Settles};
constexpr int kEndCount = sizeof(kEnds) / sizeof(kEnds[0]);
const char *const kNames[] = {"early crash", "early cut", "crash",      "dip",
                              "cut",         "asked",     "late crash", "late cut",
                              "late asked",  "settles"};

bool crashes(End end) {
    return end == End::CrashBefore || end == End::CrashSoon || end == End::CrashLate;
}
bool isAsked(End end) { return end == End::AskedSoon || end == End::AskedLate; }
bool comesThrough(End end) { return end != End::CrashBefore && end != End::CutBefore; }
bool isLong(End end) {
    return end == End::CrashLate || end == End::CutLate || end == End::AskedLate ||
           end == End::Settles;
}
esp_reset_reason_t reasonAfter(End end) {
    switch (end) {
        case End::CrashBefore: return ESP_RST_INT_WDT;
        case End::CrashSoon: return ESP_RST_PANIC;
        case End::CrashLate: return ESP_RST_TASK_WDT;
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
    // The boot loader starts a new program once, and goes back by itself when
    // it has not been confirmed by the next start.
    bool loaderGoesBack = false;
    enum Mark { Fine, New, Tried } mark = Fine;
    // Nothing is known about the version before. The worst case: it homes at
    // every start.
    bool oldKnows = true;
    bool otherIsBroken = false;  // nothing can start from the other slot

    esp_reset_reason_t reason = ESP_RST_POWERON;
    int starts = 0;
    int looks = 0;  // at the whole other program
    bool homed = false;
    std::string told;
    int shows = 0;         // the starts that told it
    bool pressed = false;  // somebody presses the page after a crash at once
} device;

VersionTrial::Note note() {
    VersionTrial::Note note;
    if (!flash::stored.empty()) std::memcpy(&note, flash::stored.data(), sizeof(note));
    return note;
}

void stay(const char *where, uint32_t untilMs, bool runs = false) {
    state = where;
    motor.runs = runs;
    // The firmware looks every 500 ms. In between nothing changes here.
    nowMs += 500;
    newVersion::tick();
    if (nowMs < untilMs) nowMs = untilMs;
    newVersion::tick();
}

// The page is up for less or for more than its ten seconds.
void stayOn(const char *page, End end) {
    stay(page, nowMs + 10400);
    if (!isLong(end)) return;
    nowMs += 500;
    newVersion::tick();
}

// main.cpp's setup(), then what follows until the run ends.
void run(End end) {
    nowMs = 0;
    state = "idle";
    motor.runs = false;
    restAgain::begin();
    newVersion::begin();
    if (!comesThrough(end)) return;
    if (newVersion::rests()) restAgain::rest();
    newVersion::reached();
    device.mark = Device::Fine;  // ossmConfirmRunningImage()
    nowMs = 1000;
    if (newVersion::rests() && device.pressed) {
        stay("menu.restarted", 0);
    } else if (newVersion::rests()) {
        stayOn("menu.restarted", end);
        if (end == End::Settles) stay("menu.restarted", 130000);
        return;
    }
    stay("homing.forward", 0, true);
    device.homed = true;
    newVersion::homed();
    restAgain::homed();
    // The page about the other version comes after the home.
    if (newVersion::undone() != nullptr) {
        device.told = newVersion::undone();
        ++device.shows;
        newVersion::undoneShown();
        stay("update.failed", 0);
    }
    stayOn("menu.idle", end);
    if (end == End::Settles) stay("menu.idle", 130000);
}

// One start, until its run ends. False when it went to the other program.
bool start(End end) {
    ++device.starts;
    device.homed = false;
    device.told.clear();
    if (device.loaderGoesBack && device.mark == Device::Tried) {
        device.next = 1 - device.next;
        device.mark = Device::Fine;
    } else if (device.mark == Device::New) {
        device.mark = device.loaderGoesBack ? Device::Tried : Device::Fine;
    }
    device.active = device.next;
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
    } catch (PowerCut) {
        device.reason = ESP_RST_POWERON;
    }
    return true;
}

uint64_t running() { return device.slots[device.next]; }

// The running version loads another one (utils/update.cpp): it settles, then
// the new program is switched on, and the restart follows.
void update(uint64_t program) {
    if (running() != kOld || device.oldKnows) newVersion::settle();
    device.slots[1 - device.active] = program;
    device.next = 1 - device.active;
    device.mark = Device::New;
    device.reason = ESP_RST_SW;
}

// The person clicks the page about the other version away.
void read() { newVersion::undoneRead(); }

// A device that ran the old version for long, and one on which no version has
// settled. The third: a program that came by cable stands in the other slot.
void newDevice(bool goesBack = false) {
    flash::reset();
    device = Device();
    device.loaderGoesBack = goesBack;
    restAgain::word = 0;
}
void settledDevice(bool goesBack = false) {
    newDevice(goesBack);
    start(End::Settles);
    TEST_ASSERT_EQUAL_UINT64(kOld, note().settled);
    flash::writes = 0;
}
void olderDevice(bool goesBack = false) {
    newDevice(goesBack);
    device.oldKnows = false;
}
void thirdDevice(bool goesBack = false) {
    newDevice(goesBack);
    device.slots[0] = kThird;
    start(End::Settles);
    TEST_ASSERT_EQUAL_UINT64(kThird, note().settled);
    device.slots[0] = kOld;
    device.oldKnows = false;
    flash::writes = 0;
}

// A new version that has failed three times, and nobody has seen it.
void failThreeTimes(End end = End::CrashSoon) {
    for (int i = 0; i < 3; ++i) {
        TEST_ASSERT_TRUE(start(end));
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
    }
}

std::string nameOf(const std::vector<End> &ends) {
    std::string names;
    for (const End end : ends)
        names += std::string(names.empty() ? "" : ", ") + kNames[static_cast<int>(end)];
    return names;
}

// Every order of `length` ends, each as one call.
template <typename Play>
void everyOrder(int length, Play play) {
    int all = 1;
    for (int i = 0; i < length; ++i) all *= kEndCount;
    std::vector<End> ends(length);
    for (int number = 0; number < all; ++number) {
        int rest = number;
        for (int i = 0; i < length; ++i, rest /= kEndCount) ends[i] = kEnds[rest % kEndCount];
        play(ends);
    }
}

// Nobody can press: the OSSM has no button, or a broken one. All that somebody
// can do is to leave the page up for more than ten seconds and switch the
// device off and on. How often, until it moves by itself again? The new
// version ends each of its starts with `end`; the old one works.
int switchedOnUntilItHomes(End end) {
    int times = 0;
    int crashed = 0;
    for (int starts = 0; starts < 40; ++starts) {
        // After a crash it starts by itself. Somebody who sees it crash again
        // and again switches it off.
        if (crashed == 5) device.reason = ESP_RST_POWERON;
        crashed = device.reason == ESP_RST_POWERON ? 0 : crashed + 1;
        if (crashed == 0) ++times;
        while (!start(running() == kNew ? end : End::CutLate)) {}
        if (device.homed) return times;
    }
    return 99;
}

}  // namespace

const char *versionName() {
    const uint64_t program = device.slots[device.active];
    return program == kOld ? "1.0.1" : program == kNew ? "1.0.2" : "1.0.3";
}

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
esp_err_t esp_ota_get_partition_description(const esp_partition_t *partition,
                                            esp_app_desc_t *description) {
    if (device.slots[partition->slot] == 0) return -1;
    std::memcpy(description->app_elf_sha256, &device.slots[partition->slot], 8);
    return ESP_OK;
}
esp_err_t esp_ota_set_boot_partition(const esp_partition_t *partition) {
    ++device.looks;
    if (device.slots[partition->slot] == 0 || device.otherIsBroken) return -1;
    device.next = partition->slot;
    device.mark = Device::New;
    return ESP_OK;
}
esp_err_t esp_ota_mark_app_valid_cancel_rollback() {
    device.mark = Device::Fine;
    return ESP_OK;
}

void setUp() { newDevice(); }
void tearDown() {}

void test_a_version_that_has_settled_is_not_counted_and_writes_nothing() {
    settledDevice();
    for (int round = 0; round < 3; ++round)
        for (const End end : kEnds) TEST_ASSERT_TRUE(start(end));
    TEST_ASSERT_EQUAL_INT(0, flash::writes);
    TEST_ASSERT_EQUAL_INT(0, device.looks);
    TEST_ASSERT_EQUAL_UINT64(kOld, running());
}

void test_a_good_version_stays_after_three_writes() {
    for (const bool goesBack : {false, true}) {
        settledDevice(goesBack);
        update(kNew);
        start(End::Settles);
        TEST_ASSERT_EQUAL_INT(3, flash::writes);
        TEST_ASSERT_TRUE(device.homed);
        for (int i = 0; i < 10; ++i) start(kEnds[i % kEndCount]);
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
        TEST_ASSERT_EQUAL_INT(3, flash::writes);
        TEST_ASSERT_EQUAL_INT(0, device.looks);
    }
}

// The version before has settled: it knows how to rest, and starts at once.
void test_three_failed_starts_bring_the_settled_version_back_at_once() {
    for (const End end : {End::CrashBefore, End::CutBefore, End::CrashSoon, End::CrashLate}) {
        settledDevice();
        update(kNew);
        failThreeTimes(end);
        TEST_ASSERT_EQUAL_INT(0, device.looks);
        TEST_ASSERT_FALSE(start(end));
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        TEST_ASSERT_EQUAL_INT(1, device.looks);
        // It rests, says so once it has homed, and stays whatever happens.
        TEST_ASSERT_TRUE(start(End::CutSoon));
        TEST_ASSERT_FALSE(device.homed);
        device.pressed = true;
        TEST_ASSERT_TRUE(start(End::CutSoon));
        TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        read();
        device.pressed = false;
        const int writes = flash::writes;
        for (int i = 0; i < 20; ++i) {
            TEST_ASSERT_TRUE(start(kEnds[i % kEndCount]));
            TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
        }
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        TEST_ASSERT_EQUAL_INT(writes, flash::writes);
    }
}

// No version has settled yet, so nothing is known about the one before. It
// doesn't start after a crash: the new version rests, and the next time that
// somebody switches the OSSM on the version before is back.
void test_an_unknown_version_before_never_starts_after_a_crash() {
    for (const End end : {End::CrashSoon, End::CrashLate}) {
        olderDevice();
        update(kNew);
        failThreeTimes(end);
        for (int i = 0; i < 6; ++i) {
            TEST_ASSERT_TRUE_MESSAGE(start(end), "after a crash");
            TEST_ASSERT_FALSE(device.homed);
        }
        TEST_ASSERT_TRUE_MESSAGE(start(End::DipSoon), "after a crash");
        TEST_ASSERT_TRUE_MESSAGE(start(End::AskedLate), "after a dip");
        TEST_ASSERT_FALSE(device.homed);
        TEST_ASSERT_TRUE_MESSAGE(start(End::CutLate), "after a restart out of the rest");
        TEST_ASSERT_FALSE(device.homed);
        TEST_ASSERT_EQUAL_INT(0, device.looks);
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "switched on, the page was seen");
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        start(End::CutLate);
        TEST_ASSERT_TRUE(device.homed);
    }
}

// The plug slips while the page is up: it comes once more. A version that
// can't keep it up for ten seconds is gone after the next time all the same.
void test_an_unread_page_holds_the_way_back_up_only_once() {
    olderDevice();
    update(kNew);
    failThreeTimes();
    TEST_ASSERT_TRUE(start(End::CutSoon));
    TEST_ASSERT_TRUE_MESSAGE(start(End::CutSoon), "the plug slipped on the page");
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutSoon), "once was enough");

    // It crashes under its page.
    olderDevice();
    update(kNew);
    failThreeTimes();
    TEST_ASSERT_TRUE(start(End::CrashSoon));
    TEST_ASSERT_TRUE_MESSAGE(start(End::CutSoon), "after a crash");
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutSoon), "once was enough");

    // Read in between, the next crash has its page once more too.
    olderDevice();
    update(kNew);
    failThreeTimes();
    start(End::CutSoon);
    start(End::CrashLate);
    TEST_ASSERT_TRUE(start(End::CutSoon));
    TEST_ASSERT_TRUE_MESSAGE(start(End::CutLate), "the plug slipped on the new page");
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_FALSE(start(End::CutSoon));
}

// Another reason to rest that nobody has seen holds it up in the same way.
void test_another_unseen_rest_holds_it_up_only_once_too() {
    VersionTrial::Note note;
    note.tried = kNew;
    note.step = 2;  // through its own start
    note.failed = VersionTrial::kStarts;
    VersionTrial::Start start;
    start.program = kNew;
    start.other = kOld;
    start.asked = start.unseen = true;
    VersionTrial first(note);
    TEST_ASSERT_TRUE(first.begin(start) == Act::Store);
    TEST_ASSERT_TRUE(first.hasCrashed());
    VersionTrial second(first.note());
    TEST_ASSERT_TRUE(second.begin(start) == Act::GoBack);
}

// A program that came by cable is not the version before.
void test_a_program_that_never_settled_here_is_no_way_back() {
    for (const End end : {End::CrashBefore, End::CutBefore, End::CrashSoon, End::CrashLate}) {
        thirdDevice();
        update(kNew);
        for (int i = 0; i < 9; ++i) TEST_ASSERT_TRUE(start(end));
        for (const End then : kEnds) TEST_ASSERT_TRUE(start(then));
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
        TEST_ASSERT_EQUAL_INT(0, device.looks);
        TEST_ASSERT_EQUAL_UINT64(kNew, note().settled);
    }
}

// The version that loads the next one has settled before that one is switched
// on, also when the power goes in between.
void test_the_version_that_loads_the_next_one_is_the_one_to_come_back_to() {
    olderDevice();
    update(kNew);
    start(End::CutLate);
    TEST_ASSERT_EQUAL_UINT64(0, note().settled);
    update(kNext);
    TEST_ASSERT_EQUAL_UINT64(kNew, note().settled);
    device.reason = ESP_RST_POWERON;
    for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(start(End::CrashSoon));
    TEST_ASSERT_FALSE(start(End::CrashSoon));
    TEST_ASSERT_EQUAL_UINT64(kNew, running());
    start(End::CutLate);
    TEST_ASSERT_FALSE(device.homed);
}

// A boot loader that goes back by itself does so after one start.
void test_the_boot_loader_may_be_faster() {
    for (const End end : {End::CrashBefore, End::CutBefore}) {
        settledDevice(true);
        update(kNew);
        start(end);
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
        start(End::CutSoon);
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        TEST_ASSERT_FALSE(device.homed);
        device.pressed = true;
        start(End::CutSoon);
        TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        read();
        device.pressed = false;
        const int writes = flash::writes;
        for (int i = 0; i < 20; ++i) start(kEnds[i % kEndCount]);
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        TEST_ASSERT_EQUAL_INT(writes, flash::writes);
    }
}

void test_a_pulled_plug_after_the_start_does_not_count() {
    for (const bool goesBack : {false, true}) {
        settledDevice(goesBack);
        update(kNew);
        for (int i = 0; i < 20; ++i) {
            TEST_ASSERT_TRUE(start(i % 3 ? i % 3 == 1 ? End::CutSoon : End::DipSoon
                                         : End::AskedSoon));
            TEST_ASSERT_TRUE(device.homed);
        }
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
        TEST_ASSERT_EQUAL_UINT8(0, note().failed);
    }
}

// A pulled plug between two crashes does not begin the count again: somebody
// who sees a device crash pulls it.
void test_only_settling_ends_the_count() {
    settledDevice();
    update(kNew);
    for (const End end : {End::CrashSoon, End::CutSoon, End::CrashSoon, End::AskedSoon,
                          End::CrashSoon})
        TEST_ASSERT_TRUE(start(end));
    TEST_ASSERT_FALSE(start(End::CutSoon));
    TEST_ASSERT_EQUAL_UINT64(kOld, running());

    settledDevice();
    update(kNew);
    start(End::CrashSoon);
    start(End::CrashSoon);
    start(End::CutLate);
    start(End::Settles);
    for (int i = 0; i < 9; ++i) TEST_ASSERT_TRUE(start(End::CrashSoon));
    TEST_ASSERT_EQUAL_UINT64(kNew, running());
}

// The first start moves by itself. After a crash none does, however often the
// power goes, until the page about it has been up for ten seconds. The next
// crash brings the rest back, and no failed start is forgotten.
void test_after_a_crash_it_does_not_move_by_itself() {
    settledDevice();
    update(kNew);
    start(End::CrashSoon);
    TEST_ASSERT_TRUE(device.homed);
    for (int i = 0; i < 9; ++i) {
        start(i % 2 ? End::CutSoon : End::AskedSoon);
        TEST_ASSERT_FALSE(device.homed);
    }
    const int writes = flash::writes;
    start(End::CutLate);
    TEST_ASSERT_FALSE(device.homed);
    // Its first start, the first point, and that the crash was seen.
    TEST_ASSERT_EQUAL_INT(writes + 3, flash::writes);
    TEST_ASSERT_EQUAL_UINT8(1, note().failed);
    start(End::CrashLate);
    TEST_ASSERT_TRUE(device.homed);
    start(End::CutSoon);
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_EQUAL_UINT8(2, note().failed);
    // Two quiet minutes on the page are no proof: it has not homed.
    start(End::Settles);
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kOld, note().settled);
    start(End::Settles);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kNew, note().settled);
}

// Whoever asks for a restart from a remote or an app can't see the device: it
// rests again, however long the page was up and however often it is asked. That
// needs no room in the storage. Switched off and on it homes, and after a home
// a restart homes too.
void test_a_restart_by_software_does_not_get_past_the_rest() {
    for (const bool full : {false, true}) {
        settledDevice();
        update(kNew);
        if (full) flash::fullFrom = 0;
        start(End::CrashSoon);
        for (int i = 0; i < 9; ++i) {
            start(i % 2 ? End::AskedSoon : End::AskedLate);
            TEST_ASSERT_FALSE(device.homed);
        }
        TEST_ASSERT_TRUE(start(End::CutLate));
        TEST_ASSERT_FALSE(device.homed);
        start(End::AskedLate);
        TEST_ASSERT_TRUE(device.homed);
        start(End::CrashSoon);
        TEST_ASSERT_TRUE(device.homed);
        device.pressed = true;
        start(End::AskedSoon);
        device.pressed = false;
        start(End::CutSoon);
        TEST_ASSERT_TRUE(device.homed);
    }
    // The version that is back rests in the same way, and so does one that
    // rests although nothing is noted about it.
    settledDevice();
    update(kNew);
    failThreeTimes();
    start(End::CrashSoon);
    for (int i = 0; i < 9; ++i) {
        start(i % 2 ? End::AskedSoon : End::AskedLate);
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        TEST_ASSERT_FALSE(device.homed);
    }
    start(End::CutLate);
    flash::stored.clear();
    settledDevice();
    restAgain::rest();
    device.reason = ESP_RST_SW;
    start(End::AskedLate);
    TEST_ASSERT_FALSE(device.homed);
    start(End::CutSoon);
    TEST_ASSERT_FALSE(device.homed);
    start(End::CutSoon);
    TEST_ASSERT_TRUE(device.homed);
}

// The word for it counts only after a restart by software: a dip may leave it
// in memory, and a power cut leaves anything there.
void test_the_word_for_a_rest_counts_only_after_a_restart_by_software() {
    for (const auto why : {ESP_RST_POWERON, ESP_RST_EXT, ESP_RST_BROWNOUT, ESP_RST_PANIC,
                           ESP_RST_UNKNOWN}) {
        restAgain::rest();
        device.reason = why;
        restAgain::begin();
        TEST_ASSERT_FALSE(restAgain::rested());
    }
    device.reason = ESP_RST_SW;
    restAgain::rest();
    restAgain::begin();
    TEST_ASSERT_TRUE(restAgain::rested());
    restAgain::begin();
    TEST_ASSERT_FALSE(restAgain::rested());
    restAgain::rest();
    restAgain::homed();
    restAgain::begin();
    TEST_ASSERT_FALSE(restAgain::rested());
}

// Whoever presses has seen it, however short the page was up.
void test_a_press_ends_the_rest_for_the_next_start_too() {
    settledDevice();
    update(kNew);
    start(End::CrashSoon);
    device.pressed = true;
    start(End::CutSoon);
    device.pressed = false;
    start(End::CutSoon);
    TEST_ASSERT_TRUE(device.homed);
}

// The version that comes back rests in the same way, whatever ended the starts
// of the other one: nobody asked for the way back. At every start until its
// page has been up for ten seconds, which writes once. A crash of its own rests
// too, as long as it has news to tell.
void test_the_version_that_comes_back_does_not_move_by_itself_either() {
    for (const bool goesBack : {false, true}) {
        for (const End end :
             {End::CrashBefore, End::CutBefore, End::CrashSoon, End::CrashLate}) {
            settledDevice(goesBack);
            update(kNew);
            for (int i = 0; running() == kNew && i < 5; ++i) start(end);
            const bool bySelf = device.looks == 1;
            TEST_ASSERT_EQUAL(!goesBack || comesThrough(end), bySelf);
            start(End::CutSoon);
            TEST_ASSERT_EQUAL_UINT64(kOld, running());
            const int writes = flash::writes;
            for (int i = 0; i < 12; ++i) {
                if (i > 0) start(i % 2 ? End::CutSoon : End::CrashSoon);
                TEST_ASSERT_FALSE(device.homed);
            }
            TEST_ASSERT_EQUAL_INT(writes, flash::writes);
            start(End::CutLate);
            TEST_ASSERT_FALSE(device.homed);
            TEST_ASSERT_EQUAL_INT(writes + 1, flash::writes);
            start(End::CrashSoon);
            TEST_ASSERT_TRUE(device.homed);
            TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
            device.pressed = true;
            start(End::CutLate);
            device.pressed = false;
            TEST_ASSERT_TRUE(device.homed);
            read();
            for (int i = 0; i < 12; ++i) {
                start(i % 2 ? End::CutLate : End::CrashLate);
                TEST_ASSERT_TRUE(device.homed);
                TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
            }
        }
    }
}

// Where nobody can click it away the page would come at every start.
void test_it_is_told_in_three_starts_at_most() {
    for (const End end : {End::CutBefore, End::CrashSoon}) {
        for (const End then : {End::CutSoon, End::AskedSoon, End::CutLate, End::Settles}) {
            settledDevice();
            update(kNew);
            for (int i = 0; i < 4; ++i) start(end);
            TEST_ASSERT_EQUAL_UINT64(kOld, running());
            start(End::CutLate);
            TEST_ASSERT_FALSE(device.homed);
            const int writes = flash::writes;
            for (int i = 0; i < 12; ++i) {
                start(then);
                TEST_ASSERT_TRUE(device.homed);
                TEST_ASSERT_EQUAL_STRING(i < 3 ? "1.0.2" : "", device.told.c_str());
                TEST_ASSERT_EQUAL_INT(writes + (i < 3 ? i + 1 : 3), flash::writes);
            }
            TEST_ASSERT_EQUAL_UINT64(kOld, running());
        }
    }
}

// The crash is not forgotten when the power goes while the version is being
// sent back.
void test_a_crash_is_remembered_on_the_way_back() {
    for (const bool afterwards : {false, true}) {
        settledDevice();
        update(kNew);
        failThreeTimes();
        flash::cutAt = flash::writes;
        flash::cutAfterwards = afterwards;
        TEST_ASSERT_TRUE(start(End::CutSoon));
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
        for (int i = 0; i < 9; ++i) {
            start(running() == kNew ? End::CrashSoon : End::CutSoon);
            TEST_ASSERT_FALSE(device.homed);
        }
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
    }
}

// The program that was sent back is no longer here (another update broke off
// in its slot): there is no page to read, so nothing waits for one.
void test_a_rest_never_lasts_without_its_page() {
    settledDevice();
    update(kNew);
    for (int i = 0; i < 4; ++i) start(End::CrashSoon);
    start(End::CutSoon);
    TEST_ASSERT_FALSE(device.homed);
    device.slots[1 - device.active] = 0;
    start(End::CutSoon);
    TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
    TEST_ASSERT_TRUE(device.homed);
}

void test_without_another_program_it_goes_on() {
    device.slots[0] = kNew;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_TRUE(start(End::CrashSoon));
        TEST_ASSERT_EQUAL(i == 0, device.homed);
    }
    TEST_ASSERT_EQUAL_INT(0, device.looks);
    // Two writes in each of the first three starts, and one.
    TEST_ASSERT_EQUAL_INT(7, flash::writes);
    // Once the crash was seen it homes, and the next crash rests again.
    start(End::CutLate);
    start(End::CrashSoon);
    TEST_ASSERT_TRUE(device.homed);
    start(End::CutLate);
    TEST_ASSERT_FALSE(device.homed);
    start(End::Settles);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kNew, note().settled);
    start(End::CrashSoon);
    start(End::CutSoon);
    TEST_ASSERT_TRUE(device.homed);
}

// The version before is there and can't start (its checksum is wrong): one
// look at it, then the new one goes on.
void test_a_version_before_that_can_not_start_is_looked_at_once() {
    settledDevice();
    update(kNew);
    device.otherIsBroken = true;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_TRUE(start(End::CrashSoon));
        TEST_ASSERT_EQUAL(i == 0, device.homed);
    }
    TEST_ASSERT_EQUAL_INT(1, device.looks);
}

// Then nothing was sent back, and a pulled plug alone is no reason to rest.
void test_without_another_program_pulled_plugs_change_nothing() {
    device.slots[0] = kNew;
    for (int i = 0; i < 6; ++i) {
        start(End::CutBefore);
        TEST_ASSERT_EQUAL_UINT64(kNew, running());
    }
    start(End::CutSoon);
    TEST_ASSERT_TRUE(device.homed);
}

void test_going_back_works_as_often_as_somebody_tries_again() {
    for (const bool goesBack : {false, true}) {
        settledDevice(goesBack);
        for (int round = 0; round < 4; ++round) {
            // Read or not, the next try has its three starts.
            if (round % 2) read();
            update(kNew);
            failThreeTimes();
            TEST_ASSERT_FALSE(start(End::CrashSoon));
            device.pressed = true;
            start(End::CutSoon);
            device.pressed = false;
            TEST_ASSERT_EQUAL_UINT64(kOld, running());
            TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        }
        // And a repaired one stays.
        update(kNext);
        start(End::Settles);
        TEST_ASSERT_EQUAL_UINT64(kNext, running());
        TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
    }
}

// The version it goes back to can be one that leaves the note as it is: the
// next try has its three starts and moves in its first one.
void test_the_old_version_needs_to_know_nothing_of_it() {
    olderDevice();
    for (int round = 0; round < 3; ++round) {
        update(kNew);
        TEST_ASSERT_TRUE(start(End::CrashLate));
        TEST_ASSERT_TRUE(device.homed);
        start(End::CrashLate);
        start(End::CrashLate);
        TEST_ASSERT_TRUE(start(End::CutLate));
        TEST_ASSERT_FALSE(start(End::CutLate));
        TEST_ASSERT_EQUAL_UINT64(kOld, running());
        start(End::CutLate);
        TEST_ASSERT_TRUE(device.homed);
    }
}

// Whatever happens in whatever order, for each of the three programs that can
// stand in the other slot: the version before that has settled starts at the
// first chance, an unknown one only in a start in which the new one would home
// as well, a strange one never. And whichever version runs, it homes only when
// there is nothing that nobody has seen.
enum class Other { Settled, Older, Strange };
void everyOrderOfStarts(Other other, bool goesBack, const std::vector<End> &before) {
    everyOrder(5, [&](const std::vector<End> &ends) {
        if (other == Other::Settled) settledDevice(goesBack);
        if (other == Other::Older) olderDevice(goesBack);
        if (other == Other::Strange) thirdDevice(goesBack);
        update(kNew);
        int failed = 0;
        bool settled = false;
        bool unseen = false;  // a crash, or that it was sent back
        bool waited = false;  // the way back, for a page that nobody could read
        bool back = false;
        std::vector<End> all = before;
        all.insert(all.end(), ends.begin(), ends.end());
        const std::string names = nameOf(all);
        for (size_t i = 0; i < all.size(); ++i) {
            const End end = all[i];
            const bool first = i == 0;
            const bool crashed = !first && crashes(all[i - 1]);
            const bool rested = !first && isAsked(all[i - 1]) && !device.homed;
            const bool asked = !crashed && !rested && (first || all[i - 1] != End::DipSoon);
            if (rested && !settled && (!back || device.shows < 3)) unseen = true;
            bool goes = !back && !settled && failed >= 3 && other != Other::Strange;
            if (goes && other == Other::Older) {
                goes = asked && (!unseen || waited);
                if (asked && !goes) waited = true;
            }
            const bool stayed = start(end);
            TEST_ASSERT_EQUAL_MESSAGE(goes, !stayed, names.c_str());
            if (goes) {
                back = true;
                // It starts by itself right away, and the run goes on there.
                start(end);
                if (other == Other::Settled) unseen = true;
            }
            TEST_ASSERT_EQUAL_UINT64_MESSAGE(back ? kOld : kNew, running(), names.c_str());
            if (back && other != Other::Settled) {
                TEST_ASSERT_EQUAL_MESSAGE(comesThrough(end), device.homed, names.c_str());
                continue;
            }
            // Nothing is noted any more once a version has settled, or the one
            // that is back has told its news.
            const bool noted = back ? device.shows < 3 : !settled;
            if (comesThrough(end)) {
                TEST_ASSERT_EQUAL_MESSAGE(!unseen && !rested, device.homed, names.c_str());
                if (isLong(end) || device.homed) unseen = false;
                if (isLong(end)) waited = false;
            }
            const bool unread = unseen;
            if (noted && crashes(end)) unseen = true;
            if (back || settled) continue;
            if (end == End::Settles && device.homed) settled = true;
            if (crashes(end) || end == End::CutBefore) {
                if (failed >= 3 && unread) waited = true;
                ++failed;
            }
            // Its first start is the boot loader's to judge.
            if (goesBack && first && !comesThrough(end)) back = unseen = true;
        }
        TEST_ASSERT_LESS_OR_EQUAL_INT(1, device.looks);
        TEST_ASSERT_LESS_OR_EQUAL_INT(3, device.shows);
        TEST_ASSERT_LESS_OR_EQUAL_INT(3 * all.size() + 1, flash::writes);
    });
}
void test_every_order_of_starts() {
    for (const Other other : {Other::Settled, Other::Older, Other::Strange}) {
        for (const bool goesBack : {false, true}) everyOrderOfStarts(other, goesBack, {});
        // And from a version on that has failed three times.
        everyOrderOfStarts(other, false, {End::CrashSoon, End::CrashSoon, End::CrashSoon});
    }
}

// Whatever came before, in whatever order: an OSSM on which nobody can press
// moves by itself again once it was switched off and on twice, with a version
// that works and with one that crashes at every start, also before anybody
// could read its page. The news of a version that was sent back ends by itself
// too.
void test_nobody_ever_presses() {
    for (const Other other : {Other::Settled, Other::Older, Other::Strange}) {
        for (const End later : {End::CutLate, End::CrashBefore, End::CrashSoon, End::CrashLate}) {
            everyOrder(5, [&](const std::vector<End> &ends) {
                if (other == Other::Settled) settledDevice();
                if (other == Other::Older) olderDevice();
                if (other == Other::Strange) thirdDevice();
                update(kNew);
                for (const End end : ends) start(end);
                // One that has settled is not sent back any more, and a strange
                // program is nothing to go back to.
                const bool stays = note().settled == kNew || other == Other::Strange;
                if (stays && (later == End::CrashBefore || later == End::CrashSoon)) return;
                const std::string names = nameOf(ends) + ", then " + kNames[static_cast<int>(later)];
                TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(2, switchedOnUntilItHomes(later),
                                                      names.c_str());
                // And from then on, unless it has crashed again.
                for (int i = 0; i < 4; ++i) {
                    if (running() == kNew && crashes(later)) {
                        TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(2, switchedOnUntilItHomes(later),
                                                              names.c_str());
                    } else {
                        device.reason = ESP_RST_POWERON;
                        start(End::CutSoon);
                        TEST_ASSERT_TRUE_MESSAGE(device.homed, names.c_str());
                    }
                }
                TEST_ASSERT_LESS_OR_EQUAL_INT(3, device.shows);
                if (crashes(later)) return;
                TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
            });
        }
    }
}

// The power goes at any one of the writes, before or after it is in flash.
void test_the_power_goes_at_every_write() {
    for (const bool goesBack : {false, true}) {
        for (int cutAt = 0; cutAt < 12; ++cutAt) {
            for (const bool afterwards : {false, true}) {
                // A good version stays.
                settledDevice(goesBack);
                update(kNew);
                flash::cutAt = cutAt;
                flash::cutAfterwards = afterwards;
                for (int i = 0; i < 4; ++i) start(End::CutSoon);
                start(End::Settles);
                // Cut in its own first second, that boot loader takes it back.
                const bool inOwnStart = goesBack && (cutAt == 0 || cutAt == 1);
                TEST_ASSERT_EQUAL_UINT64(inOwnStart ? kOld : kNew, running());

                // One that crashes is gone in the end, and stays gone.
                settledDevice(goesBack);
                update(kNew);
                flash::cutAt = cutAt;
                flash::cutAfterwards = afterwards;
                for (int i = 0; i < 10; ++i)
                    start(running() == kNew ? End::CrashSoon : End::CutSoon);
                TEST_ASSERT_EQUAL_UINT64(kOld, running());
                // Nobody presses. Cut off at one of its last writes, it rests
                // or tells once more.
                TEST_ASSERT_LESS_OR_EQUAL_INT(3, switchedOnUntilItHomes(End::CutLate));
                for (int i = 0; i < 4; ++i) start(End::CutSoon);
                TEST_ASSERT_TRUE(device.homed);
                TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
                TEST_ASSERT_LESS_OR_EQUAL_INT(4, device.shows);
                for (int i = 0; i < 20; ++i) start(kEnds[i % kEndCount]);
                TEST_ASSERT_EQUAL_UINT64(kOld, running());

                // An unknown version before is back too, and never started
                // after a crash.
                olderDevice(goesBack);
                update(kNew);
                flash::cutAt = cutAt;
                flash::cutAfterwards = afterwards;
                for (int i = 0; i < 24 && running() == kNew; ++i) {
                    const bool afterCrash = device.reason == ESP_RST_PANIC;
                    const bool stayed = start(i % 5 == 4 ? End::CutSoon : End::CrashSoon);
                    if (afterCrash) TEST_ASSERT_TRUE(stayed);
                }
                TEST_ASSERT_EQUAL_UINT64(kOld, running());
            }
        }
    }
}

// Without room in the storage nothing is counted: a version that works is never
// sent back for it, however often its plug is pulled. After a crash it rests
// all the same, and it doesn't start the version before without a note, which
// would not know why it starts.
void test_a_full_storage_sends_no_version_back_and_still_rests() {
    for (int from = 0; from < 6; ++from) {
        for (int to = from + 1; to < 40; to += 3) {
            settledDevice();
            update(kNew);
            flash::fullFrom = from;
            flash::fullTo = to;
            for (int i = 0; i < 40; ++i) {
                TEST_ASSERT_TRUE(start(i % 5 == 4 ? End::Settles : End::CutSoon));
                TEST_ASSERT_EQUAL_UINT64(kNew, running());
            }
        }
    }
    // Up to the one that would send it back.
    for (int from = 0; from <= 6; ++from) {
        for (const bool broken : {false, true}) {
            settledDevice();
            update(kNew);
            flash::fullFrom = from;
            for (int i = 0; i < 12; ++i) {
                flash::broken = broken && i >= from / 2;
                TEST_ASSERT_TRUE(start(End::CrashSoon));
                TEST_ASSERT_EQUAL_MESSAGE(i == 0, device.homed, "after a crash");
            }
            TEST_ASSERT_EQUAL_UINT64(kNew, running());
            TEST_ASSERT_EQUAL_INT(0, device.looks);
            // And the way out stays.
            start(End::CutLate);
            start(End::CutLate);
            if (!broken) TEST_ASSERT_TRUE(device.homed);
        }
    }
    // One that crashes goes back once there is room again, and stays. Nothing
    // is known any more of the version before, so it waits for the switch.
    settledDevice();
    update(kNew);
    flash::fullFrom = 0;
    flash::fullTo = 9;
    int back = 0;
    for (int i = 0; i < 40; ++i) {
        TEST_ASSERT_TRUE(start(End::CrashSoon));
        if (i % 8 != 7) continue;
        device.reason = ESP_RST_POWERON;
        back += start(End::CrashSoon) ? 0 : 1;
    }
    TEST_ASSERT_EQUAL_INT(1, back);
    TEST_ASSERT_EQUAL_UINT64(kOld, running());
}

// A device that sleeps and wakes, and restarts by itself, counts crashes only.
void test_a_device_can_count_crashes_only() {
    VersionTrial::Note note;
    note.settled = kOld;
    const auto begin = [&note](bool crashed) {
        VersionTrial::Start start;
        start.program = kNew;
        start.other = kOld;
        start.crashed = crashed;
        VersionTrial trial(note);
        const Act act = trial.begin(start);
        note = trial.note();
        return act;
    };
    for (int i = 0; i < 20; ++i) TEST_ASSERT_TRUE(begin(false) == Act::Store);
    TEST_ASSERT_TRUE(begin(true) == Act::Store);
    TEST_ASSERT_TRUE(begin(false) == Act::Store);
    TEST_ASSERT_TRUE(begin(true) == Act::Store);
    TEST_ASSERT_TRUE(begin(true) == Act::GoBack);
}

// A build without a checksum can't be told from another one.
void test_a_program_without_a_checksum_is_left_alone() {
    device.slots[0] = 0;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_TRUE(start(End::CrashSoon));
        TEST_ASSERT_TRUE(device.homed);
    }
    TEST_ASSERT_EQUAL_INT(0, flash::writes);
}

// The same version loaded once more, and one that overwrote the version that
// was sent back: neither is told as sent back, and both have their starts.
void test_only_a_version_that_is_still_here_was_sent_back() {
    for (const uint64_t program : {kNew, kNext}) {
        settledDevice();
        update(kNew);
        failThreeTimes();
        TEST_ASSERT_FALSE(start(End::CrashSoon));
        start(End::CutLate);
        start(End::CutLate);
        update(program);
        device.slots[1 - device.next] = program == kNew ? kNew : kOld;
        start(End::CutLate);
        TEST_ASSERT_TRUE(device.homed);
        TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
        TEST_ASSERT_EQUAL_UINT64(program, note().tried);
        TEST_ASSERT_EQUAL_UINT8(0, note().failed);
    }
}

void test_a_long_version_is_cut_and_a_missing_one_is_empty() {
    VersionTrial::Start start;
    start.program = kNew;
    start.other = kOld;
    start.version = "10.20.300-rc1";
    VersionTrial trial;
    TEST_ASSERT_TRUE(trial.begin(start) == Act::Store);
    TEST_ASSERT_EQUAL_STRING("10.20.300-r", trial.note().name);
    start.version = nullptr;
    VersionTrial other;
    TEST_ASSERT_TRUE(other.begin(start) == Act::Store);
    TEST_ASSERT_EQUAL_STRING("", other.note().name);
    // What is not known is not told.
    other.gaveUp();
    VersionTrial old(other.note());
    start.program = kOld;
    start.other = kNew;
    old.begin(start);
    TEST_ASSERT_NULL(old.undone());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_version_that_has_settled_is_not_counted_and_writes_nothing);
    RUN_TEST(test_a_good_version_stays_after_three_writes);
    RUN_TEST(test_three_failed_starts_bring_the_settled_version_back_at_once);
    RUN_TEST(test_an_unknown_version_before_never_starts_after_a_crash);
    RUN_TEST(test_an_unread_page_holds_the_way_back_up_only_once);
    RUN_TEST(test_another_unseen_rest_holds_it_up_only_once_too);
    RUN_TEST(test_a_program_that_never_settled_here_is_no_way_back);
    RUN_TEST(test_the_version_that_loads_the_next_one_is_the_one_to_come_back_to);
    RUN_TEST(test_the_boot_loader_may_be_faster);
    RUN_TEST(test_a_pulled_plug_after_the_start_does_not_count);
    RUN_TEST(test_only_settling_ends_the_count);
    RUN_TEST(test_after_a_crash_it_does_not_move_by_itself);
    RUN_TEST(test_a_restart_by_software_does_not_get_past_the_rest);
    RUN_TEST(test_the_word_for_a_rest_counts_only_after_a_restart_by_software);
    RUN_TEST(test_a_press_ends_the_rest_for_the_next_start_too);
    RUN_TEST(test_the_version_that_comes_back_does_not_move_by_itself_either);
    RUN_TEST(test_it_is_told_in_three_starts_at_most);
    RUN_TEST(test_a_crash_is_remembered_on_the_way_back);
    RUN_TEST(test_a_rest_never_lasts_without_its_page);
    RUN_TEST(test_without_another_program_it_goes_on);
    RUN_TEST(test_a_version_before_that_can_not_start_is_looked_at_once);
    RUN_TEST(test_without_another_program_pulled_plugs_change_nothing);
    RUN_TEST(test_going_back_works_as_often_as_somebody_tries_again);
    RUN_TEST(test_the_old_version_needs_to_know_nothing_of_it);
    RUN_TEST(test_every_order_of_starts);
    RUN_TEST(test_nobody_ever_presses);
    RUN_TEST(test_the_power_goes_at_every_write);
    RUN_TEST(test_a_full_storage_sends_no_version_back_and_still_rests);
    RUN_TEST(test_a_device_can_count_crashes_only);
    RUN_TEST(test_a_program_without_a_checksum_is_left_alone);
    RUN_TEST(test_only_a_version_that_is_still_here_was_sent_back);
    RUN_TEST(test_a_long_version_is_cut_and_a_missing_one_is_empty);
    return UNITY_END();
}
