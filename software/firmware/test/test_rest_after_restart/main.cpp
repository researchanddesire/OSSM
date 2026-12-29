// The rest after a restart over many starts (docs/after-a-restart.md):
// services/restartRest.cpp and restAgain.cpp as they are in the firmware, with
// a storage, a clock and a state machine of the test's own
// (researchanddesire/rad-app#3831).

#include <Arduino.h>
#undef abs
#undef min
#undef max
#undef round

#include <unity.h>

#include <string>
#include <vector>

#include "esp_rom_sys.h"
#include "esp_system.h"
#include "nvs.h"

namespace {
uint32_t nowMs = 0;
uint32_t simulatedMillis() { return nowMs; }
esp_reset_reason_t reason = ESP_RST_POWERON;
soc_reset_reason_t chipSays = RESET_REASON_CHIP_POWER_ON;
int homes = 0;

// What services/restartRest.cpp asks of the state machine and the motor.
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

esp_reset_reason_t esp_reset_reason() { return reason; }
soc_reset_reason_t esp_rom_get_reset_reason(int) { return chipSays; }

#define OSSM_STATE_STATE_H
#define SOFTWARE_STEPPER_H
#define CONFIG_IDF_TARGET_ESP32S3 1  // it names a reset through its own USB
#define millis simulatedMillis
#include "../../src/services/restAgain.cpp"
#include "../../src/services/restartRest.cpp"
#undef millis

namespace {

// How a run ends. Nobody presses the button in any of them.
enum class End {
    CrashEarly,  // before the OSSM has asked why it restarted
    CutEarly,
    DipEarly,
    DipBeforeHome,  // the radios have started, the rod has not moved yet
    DipInHome,
    CrashSoon,  // in the first ten seconds of the page or the menu
    DipSoon,
    CutSoon,
    AskedSoon,  // a restart from a remote or an app
    CrashLate,  // after them
    CutLate,
    AskedLate,
    CrashInMode,  // in a mode that a remote or the encoder has started
    CutInMode,
};
constexpr End kEnds[] = {End::CrashEarly, End::CutEarly,    End::DipEarly,  End::DipBeforeHome,
                         End::DipInHome,  End::CrashSoon,   End::DipSoon,   End::CutSoon,
                         End::AskedSoon,  End::CrashLate,   End::CutLate,   End::AskedLate,
                         End::CrashInMode, End::CutInMode};
constexpr int kEndCount = sizeof(kEnds) / sizeof(kEnds[0]);
const char *const kNames[] = {"early crash", "early cut",  "early dip",       "dip before the home",
                              "dip in the home", "crash",  "dip",             "cut",
                              "asked",       "late crash", "late cut",        "asked late",
                              "crash in a mode", "cut in a mode"};

bool isEarly(End end) {
    return end == End::CrashEarly || end == End::CutEarly || end == End::DipEarly;
}
bool isSoon(End end) {
    return end == End::DipBeforeHome || end == End::DipInHome || end == End::CrashSoon ||
           end == End::DipSoon || end == End::CutSoon || end == End::AskedSoon;
}
bool isInMode(End end) { return end == End::CrashInMode || end == End::CutInMode; }
esp_reset_reason_t reasonAfter(End end) {
    switch (end) {
        case End::CrashEarly:
        case End::CrashSoon:
        case End::CrashLate: return ESP_RST_PANIC;
        case End::CrashInMode: return ESP_RST_TASK_WDT;
        case End::DipEarly:
        case End::DipBeforeHome:
        case End::DipInHome:
        case End::DipSoon: return ESP_RST_BROWNOUT;
        case End::AskedSoon:
        case End::AskedLate: return ESP_RST_SW;
        default: return ESP_RST_POWERON;
    }
}

void stay(const char *state, uint32_t forMs, bool runs = false) {
    machine.state = state;
    motor.runs = runs;
    // The button task looks every 25 ms, restartRest every 500 ms.
    for (uint32_t passed = 0; passed < forMs; passed += 250) {
        nowMs += 250;
        restartRest::tick();
    }
}

// One start and its run. True when the OSSM is to home by itself.
bool start(End end) {
    machine.state = "idle";
    motor.runs = false;
    nowMs += 1000;
    // A power cut takes what stands in memory.
    if (reason == ESP_RST_POWERON) restAgain::word = restartRest::sinceSwitchedOn = 0xA5A5A5A5;
    bool homed = false;
    if (!isEarly(end)) {
        restAgain::begin();
        const bool rests = restartRest::begin(true);
        if (rests) restAgain::rest();
        TEST_ASSERT_EQUAL(rests, restartRest::waitsForPress());
        stay("idle", 750);
        homed = !rests;
        if (homed && end != End::DipBeforeHome) {
            restartRest::rodMayMove();
            ++homes;
            stay("homing.forward", 1000, true);
        }
        if (homed && end != End::DipBeforeHome && end != End::DipInHome) {
            restartRest::homed();
            restAgain::homed();
            stay("menu.idle", isSoon(end) ? 2000 : 12000);
            if (isInMode(end)) {
                restartRest::modeStarts();
                stay("strokeEngine.idle", 1000, true);
            }
        } else if (!homed) {
            stay("menu.restarted", isSoon(end) ? 9000 : 12000);
        }
    }
    reason = reasonAfter(end);
    return homed;
}

void newDevice() {
    flash::there = flash::full = flash::broken = false;
    flash::writes = 0;
    reason = ESP_RST_POWERON;
    TEST_ASSERT_TRUE(start(End::CutLate));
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
// and on. How often, until it homes?
int switchedOnUntilItHomes() {
    for (int times = 1; times <= 5; ++times) {
        reason = ESP_RST_POWERON;
        if (start(End::CutLate)) return times;
    }
    return 99;
}

}  // namespace

void setUp() { newDevice(); }
void tearDown() {}

void test_a_power_cut_right_after_a_crash_does_not_hide_the_crash() {
    for (const End crash : {End::CrashSoon, End::DipSoon, End::CrashLate, End::CrashInMode}) {
        newDevice();
        start(crash);
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutSoon), "the start after the crash");
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutSoon), "the plug slipped on the page");
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "and once more");
        TEST_ASSERT_TRUE_MESSAGE(start(End::CutLate), "the page was up for ten seconds");
    }
}

// However long the page was up, and however often somebody asks.
void test_a_restart_by_software_does_not_end_the_rest() {
    for (const End crash : {End::CrashSoon, End::DipSoon, End::CrashLate, End::CrashInMode}) {
        for (const End asked : {End::AskedSoon, End::AskedLate}) {
            newDevice();
            start(crash);
            for (int i = 0; i < 5; ++i)
                TEST_ASSERT_FALSE_MESSAGE(start(asked), "a remote or an app asked");
            TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "the last one asked for");
            TEST_ASSERT_TRUE_MESSAGE(start(End::CutLate), "switched off and on");
            TEST_ASSERT_TRUE_MESSAGE(start(asked), "and from then on");
            TEST_ASSERT_TRUE_MESSAGE(start(asked), "a restart homes as usual");
        }
    }
}

// Every order of five runs. A start homes exactly when the last run was not
// ended by a crash or a dip, no restart by software ended a rest, and nothing
// is left that nobody has seen: a mode that was cut off, or a rest whose page
// was up for less than ten seconds. Dips between switching on and the first
// home change nothing.
void test_a_start_homes_only_when_nothing_is_left_unseen() {
    everyOrder(5, [](const std::vector<End> &ends) {
        newDevice();
        bool unseen = false, rested = false, still = false;
        for (const End end : ends) {
            const bool asked = reason == ESP_RST_SW;
            if (reason == ESP_RST_POWERON) still = false;
            const bool switchedOn = reason == ESP_RST_POWERON || (reason == ESP_RST_BROWNOUT && still);
            const bool rests = asked ? rested : unseen || !switchedOn;
            const bool homed = start(end);
            if (isEarly(end)) continue;
            TEST_ASSERT_EQUAL_MESSAGE(!rests, homed, nameOf(ends).c_str());
            unseen = rests ? isSoon(end) : isInMode(end);
            rested = rests;
            still = switchedOn && homed && end == End::DipBeforeHome;
        }
    });
}

// The OSSM ALT has no button, and one can break. Whatever came before, also
// with a storage that takes nothing from some moment on.
void test_nobody_ever_presses() {
    for (int fullFrom = 0; fullFrom <= 4; ++fullFrom) {
        everyOrder(4, [fullFrom](const std::vector<End> &ends) {
            newDevice();
            for (int i = 0; i < 4; ++i) {
                flash::full = i >= fullFrom;
                start(ends[i]);
            }
            TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(2, switchedOnUntilItHomes(), nameOf(ends).c_str());
            TEST_ASSERT_EQUAL_MESSAGE(1, switchedOnUntilItHomes(), "and from then on");
        });
    }
}

// A weak supply, and nobody presses. While it only gives in to the start of the
// radios, the OSSM homes as soon as it holds.
void test_dips_between_switching_on_and_the_home_do_not_rest() {
    for (const int dips : {1, 2, 3, 30}) {
        newDevice();
        homes = 0;
        for (int i = 0; i < dips; ++i)
            TEST_ASSERT_TRUE_MESSAGE(start(i % 3 == 1 ? End::DipEarly : End::DipBeforeHome) || i % 3 == 1,
                                     "it rests before the rod has moved");
        TEST_ASSERT_EQUAL_INT(0, homes);
        TEST_ASSERT_TRUE_MESSAGE(start(End::CutLate), "the supply holds");
        TEST_ASSERT_EQUAL_INT(1, homes);
    }
}

// If it gives in to every home, the rod goes out once for each time that
// somebody switches the OSSM on.
void test_dips_in_every_home_give_one_home_for_each_switching_on() {
    homes = 0;
    for (int times = 1; times <= 5; ++times) {
        TEST_ASSERT_EQUAL(ESP_RST_POWERON, reason);
        TEST_ASSERT_TRUE_MESSAGE(start(End::DipInHome), "switched on");
        for (int i = 0; i < 5; ++i)
            TEST_ASSERT_FALSE_MESSAGE(start(i % 2 ? End::DipBeforeHome : End::DipSoon), "after the dip");
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "the page stays up");
        TEST_ASSERT_EQUAL_INT(times, homes);
    }
}

// Only what counts as switched on gets this: not a restart that was asked for.
void test_a_dip_before_the_home_of_a_restart_rests() {
    start(End::AskedLate);
    TEST_ASSERT_TRUE_MESSAGE(start(End::DipBeforeHome), "asked for");
    TEST_ASSERT_FALSE_MESSAGE(start(End::DipBeforeHome), "after the dip");
}

// The tool that loads an image into the OSSM ALT resets it like that.
void test_a_reset_through_the_alts_own_usb_counts_as_switched_on() {
    for (const auto usb : {RESET_REASON_CORE_USB_UART, RESET_REASON_CORE_USB_JTAG}) {
        chipSays = usb;
        newDevice();
        reason = ESP_RST_UNKNOWN;
        TEST_ASSERT_TRUE_MESSAGE(start(End::CutInMode), "in the menu before");
        reason = ESP_RST_UNKNOWN;
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "in a mode before");
    }
    chipSays = RESET_REASON_SYS_SUPER_WDT;
    newDevice();
    reason = ESP_RST_UNKNOWN;
    TEST_ASSERT_FALSE_MESSAGE(start(End::CutLate), "another reason that has no name");
    chipSays = RESET_REASON_CHIP_POWER_ON;
}

void test_a_storage_that_takes_nothing_rests_for_this_start_only() {
    for (const bool broken : {false, true}) {
        newDevice();
        flash::full = !broken;
        flash::broken = broken;
        start(End::CrashSoon);
        TEST_ASSERT_FALSE_MESSAGE(start(End::CutSoon), "the start after the crash");
        TEST_ASSERT_TRUE_MESSAGE(start(End::CutSoon), "the next one");
    }
}

// Flash wears out, and a write holds up both cores.
void test_it_writes_once_for_many_crashes_and_never_for_an_ordinary_start() {
    for (int i = 0; i < 5; ++i) start(End::CutLate);
    TEST_ASSERT_EQUAL_INT(0, flash::writes);
    for (int i = 0; i < 20; ++i) start(End::CrashSoon);
    TEST_ASSERT_EQUAL_INT(1, flash::writes);
    start(End::CutLate);
    TEST_ASSERT_EQUAL_INT(2, flash::writes);
    TEST_ASSERT_TRUE(start(End::CutLate));
    TEST_ASSERT_EQUAL_INT(2, flash::writes);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_power_cut_right_after_a_crash_does_not_hide_the_crash);
    RUN_TEST(test_a_restart_by_software_does_not_end_the_rest);
    RUN_TEST(test_a_start_homes_only_when_nothing_is_left_unseen);
    RUN_TEST(test_nobody_ever_presses);
    RUN_TEST(test_dips_between_switching_on_and_the_home_do_not_rest);
    RUN_TEST(test_dips_in_every_home_give_one_home_for_each_switching_on);
    RUN_TEST(test_a_dip_before_the_home_of_a_restart_rests);
    RUN_TEST(test_a_reset_through_the_alts_own_usb_counts_as_switched_on);
    RUN_TEST(test_a_storage_that_takes_nothing_rests_for_this_start_only);
    RUN_TEST(test_it_writes_once_for_many_crashes_and_never_for_an_ordinary_start);
    return UNITY_END();
}
