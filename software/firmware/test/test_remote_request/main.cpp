#include <unity.h>

#include <string>

#include "services/communication/remote_request.h"

using remote_request::MenuRequest;
using remote_request::ModeRequest;
using remote_request::menuActionAllowed;
using remote_request::menuRequest;
using remote_request::modeRequest;

void setUp() {}
void tearDown() {}

static const char *const kHoming[] = {"idle", "homing", "homing.forward",
                                      "homing.backward"};
static const char *const kPlay[] = {
    "strokeEngine",        "strokeEngine.preflight", "strokeEngine.idle",
    "strokeEngine.pattern", "simplePenetration",     "simplePenetration.preflight",
    "simplePenetration.idle", "streaming",           "streaming.preflight",
    "streaming.idle", "pressureHold",        "pressureHold.preflight",
    "pressureHold.idle", "teach", "teach.idle"};
static const char *const kError[] = {"error", "error.idle", "error.help"};
static const char *const kPages[] = {
    "help.idle",        "pairing.idle",  "pairing.failed", "pairing.success.idle",
    "pairing.wifi.idle", "wifi.idle",    "update.available", "update.idle",
    "update.failed",    "update.wifi.idle", "savedPatterns.idle"};

// A RADR whose link drops while the OSSM boots, or that opens its own main
// menu (it sends go:menu each time), must not cancel homing: the OSSM was
// left unhomed and the next mode request ran it into the end stop again.
void test_menu_request_never_cancels_homing() {
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::AfterHoming, state);
}

// Stopping what a remote drives is the point of a menu request and of the
// stop on a lost link.
void test_menu_request_leaves_play_modes_and_pages() {
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::Leave, state);
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(menuRequest(state) == MenuRequest::Leave, state);
    TEST_ASSERT_TRUE(menuRequest("menu.idle") == MenuRequest::Leave);
}

void test_mode_request_presses_only_in_the_menu() {
    TEST_ASSERT_TRUE(modeRequest("menu.idle") == ModeRequest::Press);
}

// Two presses on the error page restart the processor: a remote asking for
// its mode twice restarted an OSSM that had failed to home.
void test_mode_request_never_presses_on_the_error_page() {
    for (const char *state : kError)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

void test_mode_request_waits_out_homing() {
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

// In a play mode a press moves the knob to the next control; it never
// switched modes.
void test_mode_request_is_not_a_press_in_a_play_mode() {
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::Ignore, state);
}

// On an offered update a bare press would start the install.
void test_mode_request_leaves_info_pages_first() {
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(modeRequest(state) == ModeRequest::LeaveThenPress, state);
}

void test_mode_request_does_not_end_the_belt_tension_test() {
    TEST_ASSERT_TRUE(modeRequest("beltTension.idle") == ModeRequest::Ignore);
}

// A remote asks for its mode again as soon as homing ends. The page says that
// the belt has slipped: only a person leaves it, at the machine or by going to
// the menu on the remote.
void test_mode_request_does_not_clear_the_belt_slip_alert() {
    TEST_ASSERT_TRUE(modeRequest("beltSlipAlert") == ModeRequest::Ignore);
    TEST_ASSERT_TRUE(menuRequest("beltSlipAlert") == MenuRequest::Leave);
}

// After the belt has slipped in the tension test, the next thing to move is
// the homing, and only the OSSM's own button starts it. Its state's name
// begins with "menu", so a remote that asks for the menu until it is there is
// content (every released RADR does that).
void test_nothing_from_outside_ends_the_page_after_a_belt_slip() {
    TEST_ASSERT_TRUE(modeRequest("menu.beltSlipped") == ModeRequest::Ignore);
    TEST_ASSERT_FALSE(menuActionAllowed("menu.beltSlipped", false));
    TEST_ASSERT_TRUE(menuActionAllowed("menu.beltSlipped", true));
}

// After a restart that nobody asked for the released RADR connects again and
// asks for its mode by itself. The rod stays where it is.
void test_nothing_from_outside_ends_the_page_after_a_restart() {
    TEST_ASSERT_TRUE(modeRequest("menu.restarted") == ModeRequest::Ignore);
    TEST_ASSERT_FALSE(menuActionAllowed("menu.restarted", false));
    TEST_ASSERT_TRUE(menuActionAllowed("menu.restarted", true));
    TEST_ASSERT_FALSE(remote_request::isHoming("menu.restarted"));
}

void test_only_these_pages_wait_for_the_own_button() {
    using remote_request::waitsForOwnButton;
    TEST_ASSERT_TRUE(waitsForOwnButton("beltTension.idle"));
    TEST_ASSERT_TRUE(waitsForOwnButton("beltSlipAlert"));
    TEST_ASSERT_TRUE(waitsForOwnButton("menu.beltSlipped"));
    TEST_ASSERT_TRUE(waitsForOwnButton("menu.restarted"));
    TEST_ASSERT_FALSE(waitsForOwnButton("menu"));
    TEST_ASSERT_FALSE(waitsForOwnButton("menu.idle"));
    for (const char *state : kPlay)
        TEST_ASSERT_FALSE_MESSAGE(waitsForOwnButton(state), state);
    for (const char *state : kPages)
        TEST_ASSERT_FALSE_MESSAGE(waitsForOwnButton(state), state);
}

// Also while a client writes an update directly over Bluetooth: the firmware
// then asks these rules about "update.installing", whatever page is on show.
void test_an_update_that_is_being_written_is_left_alone() {
    TEST_ASSERT_TRUE(modeRequest("update.installing") == ModeRequest::Ignore);
    TEST_ASSERT_FALSE(menuActionAllowed("update.installing", false));
    TEST_ASSERT_FALSE(menuActionAllowed("update.installing", true));
    TEST_ASSERT_TRUE(remote_request::isInUse("update.installing"));
}

void test_mode_request_ignored_while_restarting() {
    TEST_ASSERT_TRUE(modeRequest("restart") == ModeRequest::Ignore);
}

void test_menu_pages_refused_while_homing_or_on_the_error_page() {
    for (const char *state : kHoming)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, false), state);
    for (const char *state : kError)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, false), state);
    TEST_ASSERT_TRUE(menuActionAllowed("menu.idle", false));
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, false), state);
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, false), state);
}

// Restart is how a user recovers an OSSM that could not home: homing without
// motor power ends on the error page.
void test_restart_works_wherever_the_machine_stands_still() {
    for (const char *state : kError)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, true), state);
    for (const char *state : kPages)
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, true), state);
    for (const char *state : {"menu.idle", "coolDown.idle", "beltSlipAlert"})
        TEST_ASSERT_TRUE_MESSAGE(menuActionAllowed(state, true), state);
}

static const char *const kInUse[] = {
    "pressureHold.idle", "teach.idle",     "findDepth.idle", "rampTest.running",
    "beltTension.idle",  "stiffness.idle", "driveLab.idle",  "update.installing"};

void test_restart_never_breaks_into_a_machine_in_use() {
    for (const char *state : kHoming)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, true), state);
    for (const char *state : kPlay)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, true), state);
    for (const char *state : kInUse)
        TEST_ASSERT_FALSE_MESSAGE(menuActionAllowed(state, true), state);
}

// authorizeRadBle and the older name characteristic refuse these in every
// state that isInUse names, and nothing else there.
void test_only_restart_and_rename_wait_for_the_machine() {
    using remote_request::isRestartOrRename;
    TEST_ASSERT_TRUE(isRestartOrRename("system.restart", ""));
    TEST_ASSERT_TRUE(isRestartOrRename("target.set", "target.restart"));
    TEST_ASSERT_TRUE(isRestartOrRename("setting.write", "device.name"));
    TEST_ASSERT_TRUE(isRestartOrRename("setting.reset", "device.name"));
    TEST_ASSERT_FALSE(isRestartOrRename("setting.read", "device.name"));
    // What a controller sends while it plays, and every way to stop.
    for (const char *path :
         {"target.menu", "target.strokeEngine", "target.simplePenetration", "target.streaming",
          "target.home", "target.emergencyStop", "motion.position"})
        TEST_ASSERT_FALSE_MESSAGE(isRestartOrRename("target.set", path), path);
    for (const char *path : {"motion.speed", "motion.depth", "motion.stroke", "motion.sensation",
                             "motion.pattern", "setting.speedKnobAsLimit"})
        TEST_ASSERT_FALSE_MESSAGE(isRestartOrRename("setting.write", path), path);
    for (const char *operation : {"event.emit", "input.emit", "pattern.play", "pattern.stop"})
        TEST_ASSERT_FALSE_MESSAGE(isRestartOrRename(operation, ""), operation);
}

// The menu's task may write the highlighted entry between a remote's choice
// and its press. The press takes the remote's choice while one is held.
void test_a_press_for_a_remote_selects_the_remotes_entry() {
    remote_request::RemotePick pick;
    const int simplePenetration = 0, restart = 7;
    TEST_ASSERT_EQUAL(simplePenetration, pick.pressed(simplePenetration));
    pick.set(restart);
    // The menu wrote its own entry back in between.
    TEST_ASSERT_EQUAL(restart, pick.pressed(simplePenetration));
    pick.clear();
    TEST_ASSERT_EQUAL(simplePenetration, pick.pressed(simplePenetration));
}

// An app's request to pair is refused while the machine does something, so it
// never stops a play mode, a homing run or an update.
void test_a_request_to_pair_is_refused_while_the_machine_is_busy() {
    using pairing_session::Place;
    for (const char *state : kHoming)
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
    for (const char *state : kPlay)
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
    for (const char *state : kError)
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
    // The modes, settings and tests of an OSSM HAT, and the pages that wait for
    // the OSSM's own button.
    for (const char *state : kInUse)
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
    for (const char *state : {"menu.beltSlipped", "beltSlipAlert.idle"})
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
    for (const char *state : {"", "restart", "update", "update.checking", "update.installing"})
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Busy, state);
}

void test_a_request_to_pair_opens_from_the_menu_and_from_pages() {
    using pairing_session::Place;
    for (const char *state : {"pairing", "pairing.idle", "pairing.failed", "pairing.success",
                              "pairing.success.idle"})
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Window, state);
    for (const char *state :
         {"menu", "menu.idle", "help.idle", "wifi.idle", "pairing.wifi", "pairing.wifi.idle",
          "update.available", "update.idle", "update.failed", "update.wifi.idle",
          "savedPatterns.idle", "blePairing.idle", "bleForget.idle"})
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, false) == Place::Free, state);
}

// The machine waits for the end of an update over Bluetooth in its menu. A
// pairing window beside it would take memory that the update needs, and the
// restart at the end would throw its code away.
void test_a_request_to_pair_waits_for_an_update_over_bluetooth() {
    using pairing_session::Place;
    for (const char *state : {"menu.idle", "help.idle", "pairing.idle", "strokeEngine.idle"})
        TEST_ASSERT_TRUE_MESSAGE(remote_request::pairingPlace(state, true) == Place::Busy, state);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_menu_request_never_cancels_homing);
    RUN_TEST(test_menu_request_leaves_play_modes_and_pages);
    RUN_TEST(test_mode_request_presses_only_in_the_menu);
    RUN_TEST(test_mode_request_never_presses_on_the_error_page);
    RUN_TEST(test_mode_request_waits_out_homing);
    RUN_TEST(test_mode_request_does_not_end_the_belt_tension_test);
    RUN_TEST(test_mode_request_does_not_clear_the_belt_slip_alert);
    RUN_TEST(test_nothing_from_outside_ends_the_page_after_a_belt_slip);
    RUN_TEST(test_nothing_from_outside_ends_the_page_after_a_restart);
    RUN_TEST(test_only_these_pages_wait_for_the_own_button);
    RUN_TEST(test_mode_request_is_not_a_press_in_a_play_mode);
    RUN_TEST(test_mode_request_leaves_info_pages_first);
    RUN_TEST(test_an_update_that_is_being_written_is_left_alone);
    RUN_TEST(test_mode_request_ignored_while_restarting);
    RUN_TEST(test_menu_pages_refused_while_homing_or_on_the_error_page);
    RUN_TEST(test_restart_works_wherever_the_machine_stands_still);
    RUN_TEST(test_restart_never_breaks_into_a_machine_in_use);
    RUN_TEST(test_only_restart_and_rename_wait_for_the_machine);
    RUN_TEST(test_a_press_for_a_remote_selects_the_remotes_entry);
    RUN_TEST(test_a_request_to_pair_is_refused_while_the_machine_is_busy);
    RUN_TEST(test_a_request_to_pair_opens_from_the_menu_and_from_pages);
    RUN_TEST(test_a_request_to_pair_waits_for_an_update_over_bluetooth);
    return UNITY_END();
}
