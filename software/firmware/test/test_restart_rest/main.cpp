// After which starts the OSSM homes by itself, and after which it rests until
// its own button is pressed (researchanddesire/rad-app#3831).

#include <unity.h>

#include <initializer_list>

#include "restart_rest_logic.h"

using namespace restart_rest;

void setUp() {}
void tearDown() {}

namespace {
bool restsAfter(int reason, bool modeWasOpen, bool newImage = false, bool afterUpdate = false) {
    Start start;
    start.reason = reason;
    start.modeWasOpen = modeWasOpen;
    start.newImage = newImage;
    return rests(start, afterUpdate);
}
}  // namespace

// Whatever the last run was doing: a crash in the menu may follow a mode by a
// second, and an OSSM that crashes again and again never homes in between.
void test_it_rests_after_every_restart_that_nobody_asked_for() {
    for (int reason : {Panic, InterruptWatchdog, TaskWatchdog, OtherWatchdog, Brownout})
        for (const bool modeWasOpen : {false, true})
            for (const bool newImage : {false, true})
                TEST_ASSERT_TRUE_MESSAGE(restsAfter(reason, modeWasOpen, newImage), "unasked restart");
}

// Between switching on and the first home the rod has not moved: a dip there
// changes nothing. A mode that was open before still counts.
void test_a_dip_before_the_first_home_is_part_of_switching_on() {
    Start start;
    start.reason = Brownout;
    TEST_ASSERT_TRUE(rests(start));
    start.beforeItsHome = true;
    TEST_ASSERT_FALSE(rests(start));
    start.modeWasOpen = true;
    TEST_ASSERT_TRUE(rests(start));
    // Only a dip: a crash there rests.
    start.modeWasOpen = false;
    for (int reason : {Panic, InterruptWatchdog, TaskWatchdog, OtherWatchdog, Unknown}) {
        start.reason = reason;
        TEST_ASSERT_TRUE(rests(start));
    }
}

// Newer chips report a glitch in the supply under numbers of their own.
void test_it_rests_after_a_reason_that_it_does_not_know() {
    for (int reason : {static_cast<int>(Unknown), static_cast<int>(DeepSleep),
                       static_cast<int>(Sdio), 13, 14, 15, 99, -1})
        TEST_ASSERT_TRUE_MESSAGE(restsAfter(reason, false), "unknown reason");
}

void test_switching_on_homes_at_once() {
    for (int reason : {PowerOn, External, Usb, Jtag})
        TEST_ASSERT_FALSE_MESSAGE(restsAfter(reason, false), "switched on");
}

void test_a_power_cut_in_a_mode_rests() {
    for (int reason : {PowerOn, External, Usb, Jtag})
        TEST_ASSERT_TRUE_MESSAGE(restsAfter(reason, true), "cut off in a mode");
}

// Loaded by cable: somebody is at the machine, with a computer. It also lets
// the Test Rig go on after a run that was cut off in a mode.
void test_another_image_by_cable_homes_even_if_a_mode_was_open() {
    for (int reason : {PowerOn, External, Usb, Jtag})
        TEST_ASSERT_FALSE_MESSAGE(restsAfter(reason, true, true), "new image by cable");
}

// A remote may ask for the restart out of a running mode, before the note
// about that mode is gone.
void test_a_restart_that_was_asked_for_homes_at_once() {
    TEST_ASSERT_FALSE(restsAfter(Software, false));
    TEST_ASSERT_FALSE(restsAfter(Software, true));
}

// Nobody has pressed the button yet: neither a remote nor an app ends the rest.
void test_a_restart_that_was_asked_for_does_not_end_a_rest() {
    Start start;
    start.reason = Software;
    start.rested = true;
    for (const bool modeWasOpen : {false, true}) {
        start.modeWasOpen = modeWasOpen;
        TEST_ASSERT_TRUE(rests(start));
    }
    // Switched off and on: the way out without a button.
    start.modeWasOpen = false;
    for (int reason : {PowerOn, External, Usb, Jtag}) {
        start.reason = reason;
        TEST_ASSERT_FALSE(rests(start));
    }
}

void test_after_an_update_either_way_is_one_constant() {
    TEST_ASSERT_FALSE(restsAfter(Software, false, true, false));
    TEST_ASSERT_TRUE(restsAfter(Software, false, true, true));
    // It changes nothing else.
    TEST_ASSERT_FALSE(restsAfter(Software, false, false, true));
    TEST_ASSERT_FALSE(restsAfter(PowerOn, false, true, true));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_it_rests_after_every_restart_that_nobody_asked_for);
    RUN_TEST(test_a_dip_before_the_first_home_is_part_of_switching_on);
    RUN_TEST(test_it_rests_after_a_reason_that_it_does_not_know);
    RUN_TEST(test_switching_on_homes_at_once);
    RUN_TEST(test_a_power_cut_in_a_mode_rests);
    RUN_TEST(test_another_image_by_cable_homes_even_if_a_mode_was_open);
    RUN_TEST(test_a_restart_that_was_asked_for_homes_at_once);
    RUN_TEST(test_a_restart_that_was_asked_for_does_not_end_a_rest);
    RUN_TEST(test_after_an_update_either_way_is_one_constant);
    return UNITY_END();
}
