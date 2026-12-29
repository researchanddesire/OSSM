// When a Bluetooth write may change the Wi-Fi network
// (lib/OSSMLogic/src/wifi_window.h). Both write paths, `set:wifi:` and the
// pairing characteristic's `9;`, ask before they save anything.
#include <unity.h>

#include <cstring>
#include <string>

#include "services/communication/remote_request.h"
#include "wifi_window.h"

using wifi_window::decide;
using wifi_window::isSetupPage;
using wifi_window::JoinAnswer;
using wifi_window::mayOpenSetup;
using wifi_window::OfflineWait;
using wifi_window::refusal;
using wifi_window::Verdict;

void setUp() {}
void tearDown() {}

// decide(online, isPaired, setupPageShown, motionRunning)

void test_offline_machine_takes_credentials() {
    TEST_ASSERT_TRUE(decide(false, true, false, false) == Verdict::Allow);
    TEST_ASSERT_TRUE(decide(false, false, false, false) == Verdict::Allow);
}

void test_unpaired_machine_takes_credentials_online() {
    // Not yet paired, or the dashboard's answer is not known: still setup.
    TEST_ASSERT_TRUE(decide(true, false, false, false) == Verdict::Allow);
}

void test_setup_page_opens_the_window_on_a_paired_online_machine() {
    TEST_ASSERT_TRUE(decide(true, true, true, false) == Verdict::Allow);
}

void test_paired_online_machine_refuses_without_a_setup_page() {
    TEST_ASSERT_TRUE(decide(true, true, false, false) == Verdict::LockedOnline);
}

void test_motion_refuses_even_when_offline() {
    TEST_ASSERT_TRUE(decide(false, false, false, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, false, false, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, true, true, true) == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(decide(true, true, false, true) == Verdict::BusyMotion);
}

void test_refusal_answers() {
    TEST_ASSERT_NULL(refusal(Verdict::Allow));
    TEST_ASSERT_EQUAL_STRING("fail:wifi:locked", refusal(Verdict::LockedOnline));
    TEST_ASSERT_EQUAL_STRING("fail:wifi:busy_motion", refusal(Verdict::BusyMotion));
    TEST_ASSERT_EQUAL_STRING("fail:wifi:busy", refusal(Verdict::BusyJoining));
}

void test_setup_pages_by_state_name() {
    for (const char *state : {"wifi", "wifi.idle", "pairing", "pairing.idle",
                              "pairing.wifi", "pairing.wifi.idle"}) {
        TEST_ASSERT_TRUE_MESSAGE(isSetupPage(state), state);
    }
    for (const char *state :
         {"", "idle", "menu", "menu.idle", "homing.forward", "help.idle",
          "update.idle", "error.idle", "pairing.failed", "pairing.success.idle",
          "savedPatterns.idle", "strokeEngine.idle", "streaming.idle",
          "simplePenetration.idle", "wifi.closed"}) {
        TEST_ASSERT_FALSE_MESSAGE(isSetupPage(state), state);
    }
}

// The device takes "motion running" from remote_request::isPlayMode: every
// play mode, its preflight page included, and nothing else.
void test_motion_states_from_the_state_name() {
    for (const char *state :
         {"strokeEngine", "strokeEngine.preflight", "strokeEngine.idle",
          "strokeEngine.pattern", "simplePenetration.idle",
          "simplePenetration.preflight", "streaming.idle",
          "streaming.preflight", "pressureHold.idle", "teach.idle",
          "findDepth.idle", "rampTest.preflight", "rampTest.running"}) {
        TEST_ASSERT_TRUE_MESSAGE(remote_request::isPlayMode(state), state);
    }
    for (const char *state : {"idle", "homing.forward", "homing.backward",
                              "menu.idle", "wifi.idle", "pairing.idle"}) {
        TEST_ASSERT_FALSE_MESSAGE(remote_request::isPlayMode(state), state);
    }
}

// The device glue (wifi_join.hpp): one state name feeds both inputs.
static Verdict forState(bool connected, bool paired, const std::string &state) {
    return decide(connected, paired, isSetupPage(state),
                  remote_request::isPlayMode(state));
}

void test_paired_online_machine_by_state() {
    TEST_ASSERT_TRUE(forState(true, true, "menu.idle") == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(forState(true, true, "homing.forward") == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(forState(true, true, "wifi.idle") == Verdict::Allow);
    TEST_ASSERT_TRUE(forState(true, true, "pairing.idle") == Verdict::Allow);
    TEST_ASSERT_TRUE(forState(true, true, "strokeEngine.idle") == Verdict::BusyMotion);
    TEST_ASSERT_TRUE(forState(false, false, "streaming.idle") == Verdict::BusyMotion);
    // Before the state machine exists the name is empty.
    TEST_ASSERT_TRUE(forState(false, false, "") == Verdict::Allow);
}

// The device glue: a paired machine asked over Bluetooth, with no page open.
static Verdict paired(OfflineWait &wait, bool connected, uint32_t nowMs) {
    return decide(!wait.offline(connected, nowMs), true, false, false);
}

void test_a_short_break_does_not_open_a_paired_machine() {
    OfflineWait wait;
    wait.begin(1000);
    TEST_ASSERT_TRUE(paired(wait, true, 5000) == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(paired(wait, false, 5001) == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(paired(wait, false, 64999) == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(paired(wait, false, 65000) == Verdict::Allow);
    // It stays open until the machine is on Wi-Fi again.
    wait.begin(65001);
    TEST_ASSERT_TRUE(paired(wait, false, 65002) == Verdict::Allow);
    TEST_ASSERT_TRUE(paired(wait, true, 70000) == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(paired(wait, false, 70001) == Verdict::LockedOnline);
}

void test_a_restart_does_not_open_a_paired_machine() {
    // Bluetooth is up before Wi-Fi was asked to connect at all.
    OfflineWait wait;
    TEST_ASSERT_TRUE(paired(wait, false, 90000) == Verdict::LockedOnline);
    wait.begin(90000);
    TEST_ASSERT_TRUE(paired(wait, false, 90001) == Verdict::LockedOnline);
    TEST_ASSERT_TRUE(paired(wait, false, 149999) == Verdict::LockedOnline);
    // Its network is gone: the owner sets a new one from the dashboard.
    TEST_ASSERT_TRUE(paired(wait, false, 150000) == Verdict::Allow);
}

void test_looking_for_networks_again_and_again_does_not_open_it() {
    OfflineWait wait;
    wait.begin(0);
    TEST_ASSERT_TRUE(paired(wait, true, 3000) == Verdict::LockedOnline);
    for (uint32_t now = 4000; now < 600000; now += 4000) {
        wait.begin(now);
        TEST_ASSERT_TRUE(paired(wait, false, now + 3999) == Verdict::LockedOnline);
    }
}

void test_a_new_owner_never_waits() {
    // Not paired: taken in the first second, off Wi-Fi and on it.
    OfflineWait wait;
    TEST_ASSERT_TRUE(decide(!wait.offline(false, 1), false, false, false) == Verdict::Allow);
    wait.begin(1);
    TEST_ASSERT_TRUE(decide(!wait.offline(false, 2), false, false, false) == Verdict::Allow);
    TEST_ASSERT_TRUE(decide(!wait.offline(true, 3), false, false, false) == Verdict::Allow);
    // Paired with somebody else's account: the page on the machine opens it.
    TEST_ASSERT_TRUE(decide(!wait.offline(false, 4), true, true, false) == Verdict::Allow);
}

void test_who_may_open_the_setup_network() {
    // mayOpenSetup(online, isPaired, pressedOnDevice)
    TEST_ASSERT_TRUE(mayOpenSetup(true, true, true));
    TEST_ASSERT_TRUE(mayOpenSetup(true, false, false));
    TEST_ASSERT_TRUE(mayOpenSetup(false, false, false));
    TEST_ASSERT_TRUE(mayOpenSetup(false, true, false));
    TEST_ASSERT_FALSE(mayOpenSetup(true, true, false));

    // A remote's press in the seconds in which a paired machine looks for
    // networks opens nothing.
    OfflineWait wait;
    TEST_ASSERT_FALSE(wait.offline(true, 1000));
    wait.begin(2000);
    TEST_ASSERT_FALSE(mayOpenSetup(!wait.offline(false, 4000), true, false));
}

void test_the_wait_survives_the_clock() {
    OfflineWait wait;
    wait.begin(0xFFFFFF00u);
    TEST_ASSERT_FALSE(wait.offline(false, 0x100u));
    TEST_ASSERT_TRUE(wait.offline(false, 0xFFFFFF00u + 60000u));
    // Another task read the clock a moment before the wait began.
    OfflineWait other;
    other.begin(1001);
    TEST_ASSERT_FALSE(other.offline(false, 1000));
}

// What an app reads after it has sent a network.

void test_connected_is_the_station_until_a_network_comes() {
    JoinAnswer answer;
    TEST_ASSERT_TRUE(answer.connected(true, 0));
    TEST_ASSERT_FALSE(answer.connected(false, 0));
}

void test_not_connected_while_the_new_network_is_tried() {
    JoinAnswer answer;
    answer.began();
    // Still on the old network, then on the new one but not stored yet.
    TEST_ASSERT_FALSE(answer.connected(true, 1000));
    TEST_ASSERT_FALSE(answer.connected(true, 31000));
    answer.ended(true, 32000);
    TEST_ASSERT_TRUE(answer.connected(true, 32000));
    TEST_ASSERT_FALSE(answer.connected(false, 33000));
}

void test_the_old_network_is_no_success() {
    JoinAnswer answer;
    answer.began();
    answer.ended(false, 12000);
    // The app asks for 30 seconds. The OSSM is back on its old network soon.
    // A question that began just before the end counts too.
    for (uint32_t at = 11999; at < 72000; at += 500) {
        TEST_ASSERT_FALSE(answer.connected(true, at));
    }
    TEST_ASSERT_TRUE(answer.connected(true, 72000));
    // And stays so, also when the clock comes round again.
    TEST_ASSERT_TRUE(answer.connected(true, 12500));
}

void test_the_next_network_starts_afresh() {
    JoinAnswer answer;
    answer.began();
    answer.ended(false, 12000);
    answer.began();
    TEST_ASSERT_FALSE(answer.connected(true, 13000));
    answer.ended(true, 16000);
    TEST_ASSERT_TRUE(answer.connected(true, 16000));
}

void test_the_minute_survives_the_clock() {
    JoinAnswer answer;
    answer.began();
    answer.ended(false, 0xFFFFFF00u);
    TEST_ASSERT_FALSE(answer.connected(true, 0x100u));
    TEST_ASSERT_TRUE(answer.connected(true, 0xFFFFFF00u + 60000u));
}

int main(int argc, char **argv) {
    UNITY_BEGIN();
    RUN_TEST(test_connected_is_the_station_until_a_network_comes);
    RUN_TEST(test_not_connected_while_the_new_network_is_tried);
    RUN_TEST(test_the_old_network_is_no_success);
    RUN_TEST(test_the_next_network_starts_afresh);
    RUN_TEST(test_the_minute_survives_the_clock);
    RUN_TEST(test_a_short_break_does_not_open_a_paired_machine);
    RUN_TEST(test_a_restart_does_not_open_a_paired_machine);
    RUN_TEST(test_looking_for_networks_again_and_again_does_not_open_it);
    RUN_TEST(test_a_new_owner_never_waits);
    RUN_TEST(test_who_may_open_the_setup_network);
    RUN_TEST(test_the_wait_survives_the_clock);
    RUN_TEST(test_offline_machine_takes_credentials);
    RUN_TEST(test_unpaired_machine_takes_credentials_online);
    RUN_TEST(test_setup_page_opens_the_window_on_a_paired_online_machine);
    RUN_TEST(test_paired_online_machine_refuses_without_a_setup_page);
    RUN_TEST(test_motion_refuses_even_when_offline);
    RUN_TEST(test_refusal_answers);
    RUN_TEST(test_setup_pages_by_state_name);
    RUN_TEST(test_motion_states_from_the_state_name);
    RUN_TEST(test_paired_online_machine_by_state);
    return UNITY_END();
}
