#include <unity.h>

#include <initializer_list>

#include "mqtt_play_policy.h"

using mqtt_play::Step;
using mqtt_play::Window;

void setUp() {}
void tearDown() {}

void test_play_modes_want_the_broker_from_their_preflight_page() {
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("strokeEngine"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("strokeEngine.preflight"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("strokeEngine.idle"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("strokeEngine.pattern"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("simplePenetration"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("simplePenetration.preflight"));
    TEST_ASSERT_TRUE(mqtt_play::wantsBroker("simplePenetration.idle"));
}

void test_every_other_page_does_not() {
    for (const char *state :
         {"idle", "homing", "homing.forward", "homing.backward", "menu", "menu.idle", "help",
          "help.idle", "error", "error.idle", "error.help", "update", "update.checking",
          "update.available", "update.installing", "update.failed", "update.idle", "wifi",
          "wifi.idle", "pairing", "pairing.idle", "pairing.wifi", "pairing.success",
          "pairing.failed", "blePairing", "bleForget", "savedPatterns.idle", "restart",
          "streaming", "streaming.preflight", "streaming.idle", ""}) {
        TEST_ASSERT_FALSE_MESSAGE(mqtt_play::wantsBroker(state), state);
    }
    TEST_ASSERT_FALSE(mqtt_play::wantsBroker(nullptr));
}

void test_nothing_is_wanted_before_the_first_play() {
    Window window;
    TEST_ASSERT_FALSE(window.kept(0));
    TEST_ASSERT_FALSE(window.kept(1000));
    // millis() passing the grace time after boot must not look like a play that ended.
    TEST_ASSERT_FALSE(window.kept(mqtt_play::kGraceMs - 1));
    TEST_ASSERT_FALSE(window.stateChanged("homing", 100));
    TEST_ASSERT_FALSE(window.stateChanged("menu.idle", 9000));
    TEST_ASSERT_FALSE(window.kept(9001));
    TEST_ASSERT_EQUAL_UINT32(0, window.graceLeftMs(9001));
}

void test_play_opens_the_window_once() {
    Window window;
    TEST_ASSERT_TRUE(window.stateChanged("strokeEngine", 20000));
    TEST_ASSERT_TRUE(window.inPlay());
    TEST_ASSERT_TRUE(window.kept(20000));
    // The pages inside a mode are not a new play.
    TEST_ASSERT_FALSE(window.stateChanged("strokeEngine.preflight", 20001));
    TEST_ASSERT_FALSE(window.stateChanged("strokeEngine.idle", 20500));
    TEST_ASSERT_FALSE(window.stateChanged("strokeEngine.pattern", 30000));
    TEST_ASSERT_FALSE(window.stateChanged("strokeEngine.idle", 31000));
    // However long the play lasts.
    TEST_ASSERT_TRUE(window.kept(20000 + 6 * 3600 * 1000u));
    TEST_ASSERT_EQUAL_UINT32(0, window.graceLeftMs(40000));
}

void test_the_session_outlasts_play_by_the_grace_time() {
    Window window;
    window.stateChanged("simplePenetration.idle", 1000);
    TEST_ASSERT_TRUE(window.stateChanged("menu", 60000));
    TEST_ASSERT_FALSE(window.inPlay());
    TEST_ASSERT_FALSE(window.stateChanged("menu.idle", 60010));  // the grace time is not restarted
    TEST_ASSERT_TRUE(window.kept(60000));
    TEST_ASSERT_TRUE(window.kept(60000 + mqtt_play::kGraceMs - 1));
    TEST_ASSERT_EQUAL_UINT32(mqtt_play::kGraceMs - 5000, window.graceLeftMs(65000));
    TEST_ASSERT_FALSE(window.kept(60000 + mqtt_play::kGraceMs));
    TEST_ASSERT_EQUAL_UINT32(0, window.graceLeftMs(60000 + mqtt_play::kGraceMs));
    // And stays unwanted for as long as the OSSM sits in its menu.
    TEST_ASSERT_FALSE(window.kept(60000 + 3600 * 1000u));
}

void test_going_back_into_play_within_the_grace_time_keeps_the_session() {
    Window window;
    window.stateChanged("strokeEngine.idle", 1000);
    window.stateChanged("menu", 50000);
    window.stateChanged("menu.idle", 50010);
    // Another mode 20 s later: play begins again, the session was never unwanted.
    TEST_ASSERT_TRUE(window.kept(69999));
    TEST_ASSERT_TRUE(window.stateChanged("simplePenetration", 70000));
    TEST_ASSERT_TRUE(window.kept(70000 + 10 * mqtt_play::kGraceMs));
    // Homing again after an emergency stop, then back to the menu.
    TEST_ASSERT_TRUE(window.stateChanged("homing", 900000));
    TEST_ASSERT_FALSE(window.stateChanged("homing.forward", 900100));
    TEST_ASSERT_FALSE(window.stateChanged("menu", 915000));
    TEST_ASSERT_TRUE(window.kept(900000 + mqtt_play::kGraceMs - 1));
    TEST_ASSERT_FALSE(window.kept(900000 + mqtt_play::kGraceMs));
}

void test_streaming_neither_opens_nor_closes_the_window() {
    Window window;
    TEST_ASSERT_FALSE(window.stateChanged("streaming", 1000));
    TEST_ASSERT_FALSE(window.stateChanged("streaming.idle", 2000));
    TEST_ASSERT_FALSE(window.kept(2000));
    TEST_ASSERT_FALSE(window.stateChanged("menu", 3000));
    TEST_ASSERT_FALSE(window.kept(3000));
    // An app that switches from Stroke Engine to streaming without the menu
    // keeps the session it has; the grace time starts when streaming closes.
    TEST_ASSERT_TRUE(window.stateChanged("strokeEngine.idle", 10000));
    TEST_ASSERT_FALSE(window.stateChanged("streaming", 20000));
    TEST_ASSERT_FALSE(window.stateChanged("streaming.idle", 20100));
    TEST_ASSERT_TRUE(window.kept(20000 + 2 * mqtt_play::kGraceMs));
    TEST_ASSERT_TRUE(window.stateChanged("menu", 200000));
    TEST_ASSERT_TRUE(window.kept(200000 + mqtt_play::kGraceMs - 1));
    TEST_ASSERT_FALSE(window.kept(200000 + mqtt_play::kGraceMs));
}

void test_the_millisecond_clock_may_wrap() {
    Window window;
    const uint32_t nearWrap = 0xFFFFFFFFu - 10000;
    window.stateChanged("strokeEngine.idle", nearWrap - 5000);
    TEST_ASSERT_TRUE(window.stateChanged("menu", nearWrap));
    TEST_ASSERT_TRUE(window.kept(nearWrap + 20000));  // wrapped
    TEST_ASSERT_EQUAL_UINT32(mqtt_play::kGraceMs - 20000, window.graceLeftMs(nearWrap + 20000));
    TEST_ASSERT_FALSE(window.kept(nearWrap + mqtt_play::kGraceMs));
}

void test_a_client_is_started_only_while_a_play_mode_is_open() {
    TEST_ASSERT_TRUE(Step::Start == mqtt_play::step(true, true, false, false, false, false));
    // Already running, a start already waiting for RAM, or a pause (a TLS
    // job): nothing to add. The pause's resume starts it.
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(true, true, true, false, false, false));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(true, true, true, false, false, true));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(true, true, false, false, true, false));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(true, true, false, true, false, false));
}

void test_the_grace_time_keeps_a_session_and_starts_none() {
    // Running: left alone, with or without a session.
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, true, true, false, false, false));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, true, true, false, false, true));
    // Stopped (lost, or paused for the homing run after an emergency stop):
    // not started again until a play mode opens.
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, true, false, false, false, false));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, true, false, true, false, false));
}

void test_after_the_grace_time_the_client_is_stopped_but_never_in_the_middle_of_an_attempt() {
    TEST_ASSERT_TRUE(Step::Stop == mqtt_play::step(false, false, true, false, false, false));
    TEST_ASSERT_TRUE(Step::Wait == mqtt_play::step(false, false, true, false, false, true));
    // Not running: nothing to stop, and a start that was waiting is dropped by its own check.
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, false, false, false, false, false));
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, false, false, false, true, false));
    // A pause stops the client itself.
    TEST_ASSERT_TRUE(Step::Nothing == mqtt_play::step(false, false, true, true, false, false));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_play_modes_want_the_broker_from_their_preflight_page);
    RUN_TEST(test_every_other_page_does_not);
    RUN_TEST(test_nothing_is_wanted_before_the_first_play);
    RUN_TEST(test_play_opens_the_window_once);
    RUN_TEST(test_the_session_outlasts_play_by_the_grace_time);
    RUN_TEST(test_going_back_into_play_within_the_grace_time_keeps_the_session);
    RUN_TEST(test_streaming_neither_opens_nor_closes_the_window);
    RUN_TEST(test_the_millisecond_clock_may_wrap);
    RUN_TEST(test_a_client_is_started_only_while_a_play_mode_is_open);
    RUN_TEST(test_the_grace_time_keeps_a_session_and_starts_none);
    RUN_TEST(test_after_the_grace_time_the_client_is_stopped_but_never_in_the_middle_of_an_attempt);
    return UNITY_END();
}
