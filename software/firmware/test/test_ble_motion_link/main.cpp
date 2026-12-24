#include <unity.h>

#include <string>

#include "services/communication/controller_loss.h"
#include "services/communication/motion_link.h"
#include "services/communication/disconnect_speed.h"

using motion_link::isMotionCommand;
using motion_link::kNoConnection;
using motion_link::Owner;

void setUp() {}
void tearDown() {}

void test_motion_commands() {
    const char *motion[] = {"go:strokeEngine", "go:simplePenetration",
                            "go:streaming",    "set:speed:10",
                            "set:pattern:2",   "set:stroke:0",
                            "stream:50:100",   "go:warmUp"};
    for (const char *command : motion) {
        TEST_ASSERT_TRUE_MESSAGE(isMotionCommand(command), command);
    }
    // The force limit only caps motion: setting it takes no ownership, so
    // it never brakes a drawn pattern another link is playing.
    const char *notMotion[] = {"go:menu",  "go:restart", "go:update",
                               "go:pairing", "set:wifi:a|b", "", "garbage",
                               "set:force:30", "set:force:100",
                               "set:stiffness:0", "set:stiffness:100"};
    for (const char *command : notMotion) {
        TEST_ASSERT_FALSE_MESSAGE(isMotionCommand(command), command);
    }
}

void test_last_link_leaving_always_stops() {
    Owner owner;
    TEST_ASSERT_TRUE(owner.onDisconnect(3, 0));  // nobody ever commanded
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(owner.onDisconnect(2, 0));
    TEST_ASSERT_EQUAL(kNoConnection, owner.owner());
}

void test_radr_dropping_while_app_stays_stops_motion() {
    // P5 on the Test Rig: RADR (1) drives, the RAD App (2) watches.
    Owner owner;
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(owner.onDisconnect(1, 1));
    TEST_ASSERT_EQUAL(kNoConnection, owner.owner());
    // The app leaving later stops again (harmless: already stopped).
    TEST_ASSERT_TRUE(owner.onDisconnect(2, 0));
}

void test_watcher_leaving_does_not_stop_the_driver() {
    Owner owner;
    owner.onMotionCommand(1);
    TEST_ASSERT_FALSE(owner.onDisconnect(2, 1));
    TEST_ASSERT_EQUAL(1, owner.owner());
}

void test_latest_commander_owns_motion() {
    Owner owner;
    owner.onMotionCommand(1);
    owner.onMotionCommand(2);  // the app took over
    TEST_ASSERT_FALSE(owner.onDisconnect(1, 1));
    TEST_ASSERT_TRUE(owner.onDisconnect(2, 0));
}

void test_unattributed_motion_clears_ownership() {
    // RAD BLE requests do not say which link sent them: a RADR dropping
    // after the app drove motion over RAD BLE must not stop the app.
    Owner owner;
    owner.onMotionCommand(1);
    owner.onMotionCommand(kNoConnection);
    TEST_ASSERT_FALSE(owner.onDisconnect(1, 1));
    TEST_ASSERT_TRUE(owner.onDisconnect(2, 0));
}

void test_reconnected_handle_is_a_new_link() {
    // NimBLE reuses connection handles: after the owner left, a new link on
    // the same handle owns nothing until it commands motion.
    Owner owner;
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(owner.onDisconnect(1, 1));
    TEST_ASSERT_FALSE(owner.onDisconnect(1, 1));
}

void test_disconnect_preserves_explicit_zero_despite_old_effective_speed() {
    motion_link::DisconnectSpeed ramp;
    const uint32_t dropped = 5000;
    // Real reported state at a stopped owner disconnect: BLE 0, knob 0,
    // effective 82. An old ramp from 82 would have written 25 by 2,252 ms.
    TEST_ASSERT_FALSE(ramp.start(dropped, 82, 0));
    std::optional<float> remote = 0;
    for (uint32_t ms = dropped; ms < dropped + 13000; ++ms) {
        if (auto value = ramp.next(ms, remote)) remote = *value;
        TEST_ASSERT_EQUAL_FLOAT(0, *remote);
    }
    TEST_ASSERT_FALSE(ramp.active());
    TEST_ASSERT_FALSE(ramp.start(dropped, 82, std::nullopt));
    TEST_ASSERT_FALSE(ramp.next(dropped + 2100, std::nullopt));
    TEST_ASSERT_TRUE(ramp.start(dropped, 0, 82));
}

void test_positive_shutdown_survives_observers_until_new_drive_or_zero() {
    motion_link::DisconnectSpeed ramp;
    Owner owner;
    owner.onMotionCommand(7);
    TEST_ASSERT_TRUE(owner.onDisconnect(7, 1));
    const uint32_t start = UINT32_MAX - 1200;
    std::optional<float> remote = 82;
    TEST_ASSERT_FALSE(ramp.start(start, 82, remote));
    TEST_ASSERT_FALSE(ramp.next(start + 999, remote));
    // Passive connect, reads and an unrelated observer disconnect have no
    // ownership. A last observer leaving cannot restart the original wait.
    TEST_ASSERT_FALSE(owner.onDisconnect(9, 1));
    TEST_ASSERT_FALSE(ramp.start(start + 1400, 82, remote));
    for (unsigned ms = 1000; ms <= 3000; ms += 50) {
        if (auto value = ramp.next(start + ms, remote)) {
            TEST_ASSERT_TRUE(*value <= *remote && *value >= 0);
            remote = *value;
        }
        if (ms == 2250) TEST_ASSERT_EQUAL_FLOAT(25, *remote);
    }
    TEST_ASSERT_EQUAL_FLOAT(0, *remote);
    TEST_ASSERT_FALSE(ramp.active());
    ramp.start(100, 82, 35);
    const auto lower = ramp.next(2100, 35);
    TEST_ASSERT_TRUE(lower && *lower <= 17);
    TEST_ASSERT_FALSE(ramp.next(2200, 0));
    TEST_ASSERT_FALSE(ramp.active());
    ramp.start(100, 35, 35);
    owner.onMotionCommand(9);
    ramp.cancel();
    TEST_ASSERT_FALSE(ramp.next(2400, 65));
    TEST_ASSERT_EQUAL_UINT(9, owner.owner());
}

// A speed of zero is a stop. It ends a drawn loop, and the motion stays with
// the client that drives it.
void test_a_zero_speed_stops_without_taking_the_motion() {
    Owner owner;
    owner.onMotionCommand(1);
    int stops = 0;
    TEST_ASSERT_FALSE(owner.takeCommand(2, "set:speed:0", [&] { ++stops; }));
    owner.onSpeed(2, 0);
    TEST_ASSERT_EQUAL_INT(1, stops);
    TEST_ASSERT_EQUAL(1, owner.owner());
    TEST_ASSERT_FALSE(owner.onDisconnect(2, 1));

    owner.onSpeed(1, 0);  // its own zero gives nothing away either
    TEST_ASSERT_EQUAL(1, owner.owner());
    owner.onSpeed(2, 0.5f);
    TEST_ASSERT_EQUAL(2, owner.owner());
    TEST_ASSERT_TRUE(owner.takeCommand(1, "set:speed:1", [&] { ++stops; }));
    TEST_ASSERT_EQUAL(1, owner.owner());
    // Other settings at zero aren't stops.
    TEST_ASSERT_TRUE(owner.takeCommand(2, "set:depth:0", [&] { ++stops; }));
    TEST_ASSERT_EQUAL(2, owner.owner());
}

// The machine as controllerGone() sees it.
struct FakeMachine {
    std::optional<float> remote;
    float applied = 0;
    bool zeroWaits = false, braking = false;
    std::string calls;

    bool dropQueuedSpeeds() { calls += "drop "; return zeroWaits; }
    void setSpeed(float value) { calls += "speed "; remote = value; }
    std::optional<float> remoteSpeed() { return remote; }
    float speed() { return applied; }
    bool brakeDrawnPattern() {
        calls += "brake ";
        if (braking) remote = 0;
        return braking;
    }
};

using motion_link::AfterLoss;
using motion_link::controllerGone;

void test_a_controller_that_goes_leads_to_the_menu() {
    Owner owner;
    motion_link::DisconnectSpeed ramp;
    FakeMachine machine;
    machine.remote = machine.applied = 60;
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(AfterLoss::Menu == controllerGone(owner, ramp, 1, 0, 1000, machine));
    TEST_ASSERT_EQUAL_STRING("drop brake ", machine.calls.c_str());
    TEST_ASSERT_EQUAL(kNoConnection, owner.owner());
    // The menu request ends the mode at once; the remote speed eases out behind it.
    TEST_ASSERT_TRUE(ramp.active());
    TEST_ASSERT_EQUAL_FLOAT(0, *ramp.next(4000, machine.remote));
}

void test_a_waiting_or_resting_speed_is_zero_at_once() {
    for (const bool zeroWaits : {true, false}) {
        Owner owner;
        motion_link::DisconnectSpeed ramp;
        FakeMachine machine;
        machine.remote = 60;
        machine.applied = zeroWaits ? 60 : 0;
        machine.zeroWaits = zeroWaits;
        TEST_ASSERT_TRUE(AfterLoss::Menu == controllerGone(owner, ramp, 1, 0, 1000, machine));
        TEST_ASSERT_EQUAL_FLOAT(0, *machine.remote);
        TEST_ASSERT_FALSE(ramp.active());
    }
}

void test_a_drawing_brakes_before_the_menu() {
    Owner owner;
    motion_link::DisconnectSpeed ramp;
    FakeMachine machine;
    machine.remote = machine.applied = 60;
    machine.braking = true;
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(AfterLoss::MenuAfterBrake == controllerGone(owner, ramp, 1, 1, 1000, machine));
    TEST_ASSERT_FALSE(ramp.active());
}

void test_a_client_that_does_not_drive_changes_nothing_when_it_goes() {
    Owner owner;
    motion_link::DisconnectSpeed ramp;
    FakeMachine machine;
    machine.remote = machine.applied = 60;
    owner.onMotionCommand(1);
    TEST_ASSERT_TRUE(AfterLoss::KeepGoing == controllerGone(owner, ramp, 2, 1, 1000, machine));
    TEST_ASSERT_EQUAL_STRING("", machine.calls.c_str());
    TEST_ASSERT_EQUAL_FLOAT(60, *machine.remote);
    TEST_ASSERT_EQUAL(1, owner.owner());
    // Without another client there is nobody left at the controls, whoever
    // started the motion: the same as for the last connection that drops.
    TEST_ASSERT_TRUE(AfterLoss::Menu == controllerGone(owner, ramp, 2, 0, 1000, machine));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_motion_commands);
    RUN_TEST(test_disconnect_preserves_explicit_zero_despite_old_effective_speed);
    RUN_TEST(test_positive_shutdown_survives_observers_until_new_drive_or_zero);
    RUN_TEST(test_last_link_leaving_always_stops);
    RUN_TEST(test_radr_dropping_while_app_stays_stops_motion);
    RUN_TEST(test_watcher_leaving_does_not_stop_the_driver);
    RUN_TEST(test_latest_commander_owns_motion);
    RUN_TEST(test_unattributed_motion_clears_ownership);
    RUN_TEST(test_reconnected_handle_is_a_new_link);
    RUN_TEST(test_a_zero_speed_stops_without_taking_the_motion);
    RUN_TEST(test_a_controller_that_goes_leads_to_the_menu);
    RUN_TEST(test_a_waiting_or_resting_speed_is_zero_at_once);
    RUN_TEST(test_a_drawing_brakes_before_the_menu);
    RUN_TEST(test_a_client_that_does_not_drive_changes_nothing_when_it_goes);
    return UNITY_END();
}
