#include <unity.h>

#include <cstdint>
#include <vector>

#include "sign_in_schedule.h"

using namespace sign_in_schedule;

void setUp() {}
void tearDown() {}

namespace {

// An OSSM that is online, has room and has had an answer before.
Look ready(uint32_t nowMs) {
    Look look;
    look.nowMs = nowMs;
    look.wifiUp = true;
    look.fits = true;
    return look;
}

// Runs looks from `fromMs` as the timer does, each `delayMs` after the last,
// until one asks for something or `untilMs` is over.
struct Run {
    Plan last;
    uint32_t atMs = 0;
    int looks = 0;
    std::vector<uint32_t> mqttAtMs;
};

template <typename At>
Run lookUntil(Schedule &schedule, uint32_t fromMs, uint32_t untilMs, At at) {
    Run run;
    uint32_t nowMs = fromMs;
    while (nowMs <= untilMs) {
        run.last = schedule.look(at(nowMs));
        run.atMs = nowMs;
        run.looks++;
        if (run.last.startMqtt) run.mqttAtMs.push_back(nowMs);
        if (run.last.action != Action::LookAgain) break;
        TEST_ASSERT_GREATER_THAN_UINT32(0, run.last.delayMs);
        nowMs += run.last.delayMs;
    }
    return run;
}

}  // namespace

void test_signs_in_once_and_then_lets_mqtt_up() {
    Schedule schedule;
    const Plan first = schedule.look(ready(1000));
    TEST_ASSERT_EQUAL(Action::SignIn, first.action);
    TEST_ASSERT_FALSE(first.startMqtt);

    const Plan end = schedule.ended(true, false, 2500);
    TEST_ASSERT_EQUAL(Action::Finish, end.action);
    TEST_ASSERT_TRUE(end.startMqtt);
}

void test_without_wifi_it_waits_and_signs_in_when_the_network_comes() {
    Schedule schedule;
    const auto withoutWifi = [](uint32_t nowMs) {
        Look look = ready(nowMs);
        look.wifiUp = false;
        look.neverAnswered = true;
        return look;
    };
    // Ten minutes on the shelf: MQTT needs Wi-Fi too, so it isn't asked for.
    const Run offline = lookUntil(schedule, 1000, 600000, withoutWifi);
    TEST_ASSERT_EQUAL(Action::LookAgain, offline.last.action);
    TEST_ASSERT_EQUAL_UINT32(0, offline.mqttAtMs.size());

    // Somebody sends the network over Bluetooth.
    const Plan online = schedule.look(ready(offline.atMs + kLookMs));
    TEST_ASSERT_EQUAL(Action::SignIn, online.action);
}

void test_mqtt_stops_waiting_when_the_sign_in_finds_no_room() {
    Schedule schedule;
    const auto full = [](uint32_t nowMs) {
        Look look = ready(nowMs);
        look.fits = false;
        return look;
    };
    const Run run = lookUntil(schedule, 1000, 3600000, full);
    TEST_ASSERT_EQUAL_UINT32(1, run.mqttAtMs.size());
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 1000 + kMqttWaitMs, run.mqttAtMs[0]);
    // After that it looks once a minute, not every two seconds.
    TEST_ASSERT_LESS_THAN(80, run.looks);
}

void test_never_a_sign_in_and_mqtts_start_at_once() {
    Schedule schedule;
    Look full = ready(1000);
    full.fits = false;
    schedule.look(full);
    // Room appears just when MQTT's wait is over: the sign-in goes first and
    // MQTT comes up when it has ended.
    const Plan first = schedule.look(ready(1000 + kMqttWaitMs));
    TEST_ASSERT_EQUAL(Action::SignIn, first.action);
    TEST_ASSERT_FALSE(first.startMqtt);
    TEST_ASSERT_TRUE(schedule.ended(true, false, 18000).startMqtt);

    Schedule other;
    other.look(full);
    full.nowMs = 1000 + kMqttWaitMs;
    const Plan none = other.look(full);
    TEST_ASSERT_TRUE(none.startMqtt);
    TEST_ASSERT_EQUAL(Action::LookAgain, none.action);
    TEST_ASSERT_EQUAL_UINT32(kLateLookMs, none.delayMs);
}

void test_waits_while_the_machine_is_busy() {
    Schedule schedule;
    Look look = ready(1000);
    look.busy = true;
    const Plan busy = schedule.look(look);
    TEST_ASSERT_EQUAL(Action::LookAgain, busy.action);
    TEST_ASSERT_EQUAL_UINT32(kLookMs, busy.delayMs);
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(ready(3000)).action);
}

// The phone that has just sent the Wi-Fi details is still linked, and the
// sign-in fits only once it has left.
void test_a_new_ossm_waits_for_the_phone_that_sets_it_up() {
    Schedule schedule;
    const auto phoneLeavesAfterAMinute = [](uint32_t nowMs) {
        Look look = ready(nowMs);
        look.neverAnswered = true;
        look.phoneLinked = nowMs < 60000;
        look.fits = !look.phoneLinked;
        return look;
    };
    // The phone is gone after 60 s: longer than MQTT normally waits, so the
    // first look without it must not hand the RAM to MQTT.
    const Run run = lookUntil(schedule, 1000, 300000, phoneLeavesAfterAMinute);
    TEST_ASSERT_EQUAL(Action::SignIn, run.last.action);
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 60000, run.atMs);
    TEST_ASSERT_EQUAL_UINT32(0, run.mqttAtMs.size());
}

void test_a_phone_that_stays_linked_does_not_keep_mqtt_down_for_ever() {
    Schedule schedule;
    const auto linked = [](uint32_t nowMs) {
        Look look = ready(nowMs);
        look.neverAnswered = true;
        look.phoneLinked = true;
        look.fits = false;
        return look;
    };
    const Run run = lookUntil(schedule, 1000, 600000, linked);
    TEST_ASSERT_EQUAL_UINT32(1, run.mqttAtMs.size());
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 1000 + kMqttWaitInSetupMs, run.mqttAtMs[0]);
}

void test_an_ossm_with_a_stored_answer_does_not_wait_for_a_linked_remote() {
    Schedule schedule;
    const auto linked = [](uint32_t nowMs) {
        Look look = ready(nowMs);
        look.phoneLinked = true;
        look.fits = false;
        return look;
    };
    const Run run = lookUntil(schedule, 1000, 60000, linked);
    TEST_ASSERT_EQUAL_UINT32(1, run.mqttAtMs.size());
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 1000 + kMqttWaitMs, run.mqttAtMs[0]);
}

void test_a_request_without_an_answer_lets_mqtt_up_and_is_tried_later() {
    Schedule schedule;
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(ready(1000)).action);
    const Plan failed = schedule.ended(false, false, 5000);
    TEST_ASSERT_EQUAL(Action::LookAgain, failed.action);
    TEST_ASSERT_TRUE(failed.startMqtt);

    // One minute, two, four ... never more than an hour apart.
    uint32_t endedMs = 5000;
    uint32_t expectedMs = kRetryMs;
    for (int attempt = 0; attempt < 12; ++attempt) {
        const Run run = lookUntil(schedule, endedMs + kLateLookMs, endedMs + 2 * kMaxRetryMs, ready);
        TEST_ASSERT_EQUAL(Action::SignIn, run.last.action);
        TEST_ASSERT_UINT32_WITHIN(kLateLookMs, endedMs + expectedMs, run.atMs);
        TEST_ASSERT_EQUAL_UINT32(0, run.mqttAtMs.size());
        endedMs = run.atMs + 1000;
        TEST_ASSERT_FALSE(schedule.ended(false, false, endedMs).startMqtt);
        expectedMs = expectedMs * 2 > kMaxRetryMs ? kMaxRetryMs : expectedMs * 2;
    }
}

void test_a_new_ossm_tries_again_before_mqtt_comes_up() {
    Schedule schedule;
    Look look = ready(1000);
    look.neverAnswered = true;
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(look).action);
    // The network was up for a moment only.
    const Plan failed = schedule.ended(false, true, 1500);
    TEST_ASSERT_FALSE(failed.startMqtt);

    const auto again = [](uint32_t nowMs) {
        Look next = ready(nowMs);
        next.neverAnswered = true;
        return next;
    };
    const Run run = lookUntil(schedule, 1500 + failed.delayMs, 60000, again);
    TEST_ASSERT_EQUAL(Action::SignIn, run.last.action);
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 1500 + kSetupRetryMs, run.atMs);
    TEST_ASSERT_EQUAL_UINT32(0, run.mqttAtMs.size());

    // The request hung until long after MQTT's wait was over: no third try,
    // however much room there is.
    schedule.ended(false, true, 40000);
    const Plan late = schedule.look(again(46000));
    TEST_ASSERT_TRUE(late.startMqtt);
    TEST_ASSERT_EQUAL(Action::LookAgain, late.action);
}

void test_the_pairing_pages_answer_is_enough() {
    Schedule schedule;
    Look look = ready(1000);
    look.pageAnswered = true;
    const Plan plan = schedule.look(look);
    TEST_ASSERT_EQUAL(Action::Finish, plan.action);
    TEST_ASSERT_TRUE(plan.startMqtt);
}

void test_a_task_that_cannot_be_created_is_tried_again() {
    Schedule schedule;
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(ready(1000)).action);
    const Plan plan = schedule.notStarted(1000);
    TEST_ASSERT_EQUAL(Action::LookAgain, plan.action);
    TEST_ASSERT_EQUAL_UINT32(kLookMs, plan.delayMs);
    TEST_ASSERT_FALSE(plan.startMqtt);
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(ready(3000)).action);
}

void test_a_task_that_can_never_be_created_does_not_keep_mqtt_down() {
    Schedule schedule;
    uint32_t nowMs = 1000;
    uint32_t mqttAtMs = 0;
    while (nowMs < 60000 && mqttAtMs == 0) {
        Plan plan = schedule.look(ready(nowMs));
        if (plan.startMqtt) mqttAtMs = nowMs;
        if (plan.action == Action::SignIn) plan = schedule.notStarted(nowMs);
        nowMs += plan.delayMs;
    }
    TEST_ASSERT_UINT32_WITHIN(kLookMs, 1000 + kMqttWaitMs, mqttAtMs);
}

void test_the_wait_starts_again_when_wifi_was_lost() {
    Schedule schedule;
    Look full = ready(1000);
    full.fits = false;
    schedule.look(full);
    Look offline = ready(10000);
    offline.wifiUp = false;
    schedule.look(offline);
    // Back after a while: the sign-in gets its chance before MQTT again.
    TEST_ASSERT_EQUAL(Action::SignIn, schedule.look(ready(30000)).action);
}

void test_survives_the_wrap_of_the_clock() {
    Schedule schedule;
    const uint32_t start = 0xFFFFF000u;
    Look full = ready(start);
    full.fits = false;
    TEST_ASSERT_FALSE(schedule.look(full).startMqtt);
    full.nowMs = start + kMqttWaitMs - 1;
    TEST_ASSERT_FALSE(schedule.look(full).startMqtt);
    full.nowMs = start + kMqttWaitMs;
    TEST_ASSERT_TRUE(schedule.look(full).startMqtt);
}

void test_which_answers_end_the_question() {
    for (const int status : {200, 400, 401, 403, 404, 410}) TEST_ASSERT_TRUE(isAnswer(status));
    for (const int status : {0, 301, 408, 429, 500, 502, 503, 504}) TEST_ASSERT_FALSE(isAnswer(status));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_signs_in_once_and_then_lets_mqtt_up);
    RUN_TEST(test_without_wifi_it_waits_and_signs_in_when_the_network_comes);
    RUN_TEST(test_mqtt_stops_waiting_when_the_sign_in_finds_no_room);
    RUN_TEST(test_never_a_sign_in_and_mqtts_start_at_once);
    RUN_TEST(test_waits_while_the_machine_is_busy);
    RUN_TEST(test_a_new_ossm_waits_for_the_phone_that_sets_it_up);
    RUN_TEST(test_a_phone_that_stays_linked_does_not_keep_mqtt_down_for_ever);
    RUN_TEST(test_an_ossm_with_a_stored_answer_does_not_wait_for_a_linked_remote);
    RUN_TEST(test_a_request_without_an_answer_lets_mqtt_up_and_is_tried_later);
    RUN_TEST(test_a_new_ossm_tries_again_before_mqtt_comes_up);
    RUN_TEST(test_the_pairing_pages_answer_is_enough);
    RUN_TEST(test_a_task_that_cannot_be_created_is_tried_again);
    RUN_TEST(test_a_task_that_can_never_be_created_does_not_keep_mqtt_down);
    RUN_TEST(test_the_wait_starts_again_when_wifi_was_lost);
    RUN_TEST(test_survives_the_wrap_of_the_clock);
    RUN_TEST(test_which_answers_end_the_question);
    return UNITY_END();
}
