// The real reporter of the plays (src/ossm/session_reporter.cpp) with the real
// memory of the owner (OwnerMemory): who gets to know of which play. Its timer
// and its task run in simulated time.

#include <Arduino.h>
#include <ArduinoJson.h>
#include <unity.h>

#undef abs
#undef round
#undef min
#undef max

#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "pairing_session.h"

#define ESP_LOGE(tag, ...)
#define portENTER_CRITICAL(mux) (void)(mux)
#define portEXIT_CRITICAL(mux) (void)(mux)
#define portMUX_INITIALIZER_UNLOCKED 0
#define pdMS_TO_TICKS(ms) (ms)
#define pdPASS 1
#define configMINIMAL_STACK_SIZE 768
#define tskIDLE_PRIORITY 0
using portMUX_TYPE = int;

// services/tasks.h
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
constexpr int operationTaskCore = 0;
}
void vTaskDelay(uint32_t ms);
void vTaskDelete(void *) {}
int xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int, void *, int);

// ossm/state/state.h
#define OSSM_STATE_STATE_H

// ossm/OSSM.h
#define OSSM_SOFTWARE_OSSM_H
#include "ossm/state_json.hpp"
struct OSSM {
    StateJsonInput stateInput() {
        StateJsonInput input;
        input.state = "strokeEngine.idle";
        return input;
    }
} machine, *ossm = &machine;

// services/communication/mqtt.h
#define LOCKBOX_MQTT_H
extern String sessionId;
bool mqttSessionUp();
bool mqttDelivered(int id);
int mqttPublishState(const char *payload, size_t length, int qos);

#include "../../src/ossm/session_reporter.cpp"

SettingPercents settings;
String sessionId;

namespace {

pairing_session::OwnerMemory *owner = nullptr;
uint32_t nowMs = 0;
uint64_t revision = 0;  // of the play that is on, 0 without one
uint64_t lastRevision = 0;
bool brokerUp = true;

void (*timerTask)(void *) = nullptr;
int64_t timerAtMs = -1;
void (*reportingTask)(void *) = nullptr;
std::multimap<uint32_t, std::function<void()>> plan;

// The session ids the dashboard got, once each, in the order of their first
// message, and the ones whose last message it got.
std::vector<std::string> told, ended;

void note(std::vector<std::string> &list, const std::string &id) {
    for (const auto &one : list)
        if (one == id) return;
    list.push_back(id);
}

bool wasTold(const std::string &id) {
    for (const auto &one : told)
        if (one == id) return true;
    return false;
}

void tick() {
    ++nowMs;
    while (!plan.empty() && plan.begin()->first <= nowMs) {
        const auto step = plan.begin()->second;
        plan.erase(plan.begin());
        step();
    }
    if (timerAtMs >= 0 && nowMs >= timerAtMs) {
        timerAtMs = -1;
        timerTask(nullptr);
    }
}

// Until this moment, and until the reporter's task has ended.
void runUntil(uint32_t ms) {
    while (nowMs < ms) {
        if (reportingTask != nullptr) {
            const auto task = reportingTask;
            reportingTask = nullptr;
            task(nullptr);
        } else {
            tick();
        }
    }
}

void at(uint32_t ms, std::function<void()> step) { plan.emplace(ms, std::move(step)); }

// A play from `from` to `to`. Its mode asks every 100 ms.
void play(const char *id, uint32_t from, uint32_t to) {
    at(from, [id] { sessionId = id; });
    const uint64_t mine = ++lastRevision;
    at(from, [mine] { revision = mine; });
    for (uint32_t ms = from; ms < to; ms += 100) at(ms, [mine] { session_reporter::count(mine); });
    at(to, [] { revision = 0; });
}

// The dashboard's answers, as pages/pairing.cpp takes them in.
void paired() { owner->answered(true); }
void notPaired() { owner->answered(false); }
void newCode() { owner->codeIsOut(true); owner->answered(false); }
void codeRanOut() { owner->codeIsOut(false); owner->answered(false); }

constexpr uint32_t minute = 60000;

}  // namespace

void vTaskDelay(uint32_t ms) {
    while (ms-- > 0) tick();
}
int xTaskCreatePinnedToCore(void (*task)(void *), const char *, uint32_t, void *, int, void *, int) {
    reportingTask = task;
    return pdPASS;
}
esp_err_t esp_timer_create(const esp_timer_create_args_t *arguments, esp_timer_handle_t *handle) {
    static int one;
    timerTask = arguments->callback;
    *handle = &one;
    return ESP_OK;
}
esp_err_t esp_timer_start_once(esp_timer_handle_t, uint64_t us) {
    if (timerAtMs >= 0) return ESP_FAIL;
    timerAtMs = nowMs + us / 1000;
    return ESP_OK;
}
esp_err_t esp_timer_stop(esp_timer_handle_t) {
    timerAtMs = -1;
    return ESP_OK;
}

float getMotorPositionMm() { return 50 + 40 * std::sin(nowMs / 200.0f); }
bool motorSafetyEventCurrent(uint64_t asked) { return asked == revision; }
bool mqttSessionUp() { return brokerUp; }
bool mqttDelivered(int) { return brokerUp; }
int mqttPublishState(const char *payload, size_t length, int qos) {
    JsonDocument message;
    TEST_ASSERT_FALSE(deserializeJson(message, payload, length));
    const std::string id = message["sessionId"].as<const char *>();
    note(told, id);
    if (qos == 1) note(ended, id);
    return 1;
}

namespace pages {
bool mayHaveOwner() { return owner->mayHaveOwner(); }
uint32_t timesWithoutOwner() { return owner->timesFree(); }
}  // namespace pages

void setUp() {
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([]() -> unsigned long { return nowMs; });
    delete owner;
    owner = new pairing_session::OwnerMemory;
    // What the test before left behind goes the way it goes on the OSSM.
    owner->answered(false);
    brokerUp = false;
    runUntil(nowMs + 2000);
    delete owner;
    owner = new pairing_session::OwnerMemory;
    told.clear();
    ended.clear();
    plan.clear();
    nowMs = 0;
    timerAtMs = timerAtMs < 0 ? -1 : 0;
    brokerUp = true;
}
void tearDown() {}

void test_an_owner_gets_every_play() {
    paired();
    play("first", 1000, minute);
    play("second", 2 * minute, 3 * minute);
    runUntil(4 * minute);
    TEST_ASSERT_EQUAL(2, told.size());
    TEST_ASSERT_EQUAL(2, ended.size());
}

void test_a_play_without_a_connection_is_told_when_there_is_one() {
    paired();
    brokerUp = false;
    play("alone", 1000, minute);
    at(5 * minute, [] { brokerUp = true; });
    runUntil(4 * minute);
    TEST_ASSERT_EQUAL(0, told.size());
    runUntil(6 * minute);
    TEST_ASSERT_TRUE(wasTold("alone"));
}

// An app may have claimed this OSSM, and the sign-in has had no answer yet.
void test_an_owner_that_the_OSSM_does_not_know_of_gets_the_plays() {
    play("early", 1000, minute);
    at(2 * minute, paired);
    runUntil(3 * minute);
    TEST_ASSERT_TRUE(wasTold("early"));
}

void test_an_OSSM_without_an_owner_tells_nothing() {
    notPaired();
    play("nobody", 1000, minute);
    at(2 * minute, paired);
    runUntil(3 * minute);
    TEST_ASSERT_EQUAL(0, told.size());
}

// The last owner's play still waits for a connection when the pairing page
// shows a new code. The next owner uses the code before the OSSM is connected.
void test_the_next_owner_never_gets_a_play_of_the_last_one() {
    paired();
    brokerUp = false;
    play("last owner", 1000, minute);
    play("last owner again", 2 * minute, 3 * minute);
    at(4 * minute, newCode);
    at(5 * minute, paired);
    at(5 * minute + 1, [] { brokerUp = true; });
    play("next owner", 6 * minute, 7 * minute);
    runUntil(8 * minute);
    TEST_ASSERT_FALSE(wasTold("last owner"));
    TEST_ASSERT_FALSE(wasTold("last owner again"));
    TEST_ASSERT_TRUE(wasTold("next owner"));
}

// The same within a second: nothing has looked at the plays in between.
void test_a_code_that_is_used_at_once_brings_no_old_play_either() {
    paired();
    brokerUp = false;
    play("last owner", 1000, minute);
    at(4 * minute, [] {
        newCode();
        paired();
        brokerUp = true;
    });
    runUntil(5 * minute);
    TEST_ASSERT_EQUAL(0, told.size());
}

// The last owner unpaired it on the dashboard while somebody plays.
void test_a_play_that_goes_on_ends_for_the_dashboard_with_its_owner() {
    paired();
    brokerUp = false;
    play("last owner", 1000, 5 * minute);
    at(2 * minute, notPaired);
    at(3 * minute, paired);
    at(3 * minute + 1, [] { brokerUp = true; });
    runUntil(6 * minute);
    TEST_ASSERT_EQUAL(0, told.size());
}

// Whoever plays while a code is out may be the one who has just used it.
void test_a_play_since_the_code_is_told_to_its_new_owner() {
    newCode();
    play("new owner", 1000, minute);
    at(2 * minute, paired);
    runUntil(3 * minute);
    TEST_ASSERT_TRUE(wasTold("new owner"));
}

void test_a_code_that_nobody_used_leaves_no_play_behind() {
    newCode();
    brokerUp = false;
    play("nobody", 1000, minute);
    at(2 * minute, codeRanOut);
    at(3 * minute, newCode);
    at(4 * minute, [] {
        paired();
        brokerUp = true;
    });
    runUntil(5 * minute);
    TEST_ASSERT_EQUAL(0, told.size());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_an_owner_gets_every_play);
    RUN_TEST(test_a_play_without_a_connection_is_told_when_there_is_one);
    RUN_TEST(test_an_owner_that_the_OSSM_does_not_know_of_gets_the_plays);
    RUN_TEST(test_an_OSSM_without_an_owner_tells_nothing);
    RUN_TEST(test_the_next_owner_never_gets_a_play_of_the_last_one);
    RUN_TEST(test_a_code_that_is_used_at_once_brings_no_old_play_either);
    RUN_TEST(test_a_play_that_goes_on_ends_for_the_dashboard_with_its_owner);
    RUN_TEST(test_a_play_since_the_code_is_told_to_its_new_owner);
    RUN_TEST(test_a_code_that_nobody_used_leaves_no_play_behind);
    return UNITY_END();
}
