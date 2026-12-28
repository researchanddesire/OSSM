// The real Streaming task (src/ossm/streaming/streaming.cpp) on a simulated
// pulse generator (axis.h): which way the carriage goes when an app sends its
// targets like this.

#include <Arduino.h>
#include <unity.h>

// Macros that the ESP32's Arduino.h doesn't have.
#undef abs
#undef round
#undef min
#undef max

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <random>
#include <string>
#include <vector>

using std::max;
using std::min;

#define ESP_LOGD(tag, ...)
#define ESP_LOGI(tag, ...)

namespace {
int nowMs = 0;
}

// The task takes its time from here.
namespace std::chrono {
struct simulated_clock {
    using duration = std::chrono::milliseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<simulated_clock>;
    static constexpr bool is_steady = true;
    static time_point now() { return time_point(duration(nowMs)); }
};
}
#define steady_clock simulated_clock

#include "axis.h"

// Stand-ins for what needs the ESP32, its libraries or the whole state machine:
// services/stepper.h
#define SOFTWARE_STEPPER_H
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine };
void stepperTranslateFrame(StepperFrame) {}
bool enableMotorOutputs() { return true; }
Axis *stepper = nullptr;

// services/board.h
#define OSSM_SOFTWARE_BOARD_H
bool USE_LATENCY_COMPENSATION = false;

// services/communication/nimble.h
#define OSSM_NIMBLE_H

// ossm/state/session.h
#define OSSM_STATE_SESSION_H

// services/tasks.h
#define OSSM_SOFTWARE_TASKS_H
#define configMINIMAL_STACK_SIZE 768
void vTaskDelay(int ms);
#define pdMS_TO_TICKS(ms) (ms)
void vTaskDelete(void *) {}
namespace Tasks {
constexpr int stepperCore = 1, streamingPriority = 21;
bool startOperation(void (*task)(void *), const char *, uint32_t, void *, void *context, int, int) {
    task(context);
    return true;
}
}

// ossm/state/state.h
#define OSSM_STATE_STATE_H
#include "ossm/Events.h"
struct StateMachine {
    template <class State> bool is(const State &);
    template <class Event> void process_event(const Event &) {}
} machine, *stateMachine = &machine;

#include "../../src/ossm/streaming/streaming.cpp"
#include "command/command_pattern.hpp"
#include "command/commands.hpp"
#include "force_limit_logic.h"

CalibrationState calibration;
SettingPercents settings;
TargetQueue targetQueue;

// services/motorSafety.h
MotorSafetyStatus getMotorSafetyStatus() { return {}; }
bool motorSafetyEventCurrent(uint64_t) { return true; }
bool motorSafetyCanEnableOutputs() { return true; }
bool motorSafetyBeginNormalOperation(uint64_t) { return true; }

// ossm/streaming/drawn_pattern.h: no drawing plays.
namespace streaming {
void setDrawnPatternReady(uint64_t, bool, const char *) {}
uint32_t patternServiceMicros() { return 0; }
bool serviceDrawnPattern(uint64_t, uint32_t, bool *, uint32_t *) { return false; }
void loadDrawnPattern(const drawn_hold::Load &) {}
PlayWindow playWindow() { return {settings.stroke, settings.depth, settings.gradualTravel}; }
}

namespace {

// 100 mm of travel. Like the app, everything here counts in percent: 100 is
// home, 0 the far end, so 1 is also a millimetre.
constexpr float travelSteps = 2000;
double percent(int32_t steps) { return 100 + steps / 20.0; }

struct Sent {
    int atMs;
    std::string command;
};
std::vector<Sent> toSend;
std::vector<double> way;  // where the carriage is in each millisecond
int endMs = 0;

// Something that the Force Limit stops at: it takes `noticeMs` to see it.
double obstacle = -1;
int pressedMs = 0;
constexpr int noticeMs = 15;
double stoppedAt = -1;  // where the limit ended a move, until the carriage is a millimetre out
bool pushedAgain = false;

Axis axis;

// OSSM::ble_click() and the write callback before it. "guard:40" is the drive
// guard, which leaves 40 % of the acceleration from now on.
void send(const std::string &text) {
    if (text.rfind("guard:", 0) == 0) {
        axis.share = std::stoi(text.substr(6)) / 100.0f;
        return;
    }
    TEST_ASSERT_TRUE_MESSAGE(isValidBleCommand(text), text.c_str());
    const auto command = commandFromString(text.c_str());
    switch (command.command) {
        case Commands::streamPosition:
            queueTarget(command.value, command.time, command.now);
            break;
        case Commands::setSpeed: settings.speed = command.value; break;
        case Commands::setSensation: settings.sensation = command.value; break;
        case Commands::setStroke: settings.stroke = command.value; break;
        case Commands::setDepth: settings.depth = command.value; break;
        default: TEST_FAIL_MESSAGE(text.c_str());
    }
}

}  // namespace

void vTaskDelay(int ms) {
    for (; ms > 0; --ms) {
        for (const Sent &sent : toSend)
            if (sent.atMs == nowMs) send(sent.command);
        const int32_t before = axis.getCurrentPosition();
        axis.tick();
        way.push_back(percent(axis.getCurrentPosition()));
        const bool pressing = way.back() < obstacle && axis.getCurrentPosition() < before;
        pressedMs = pressing ? pressedMs + 1 : 0;
        if (way.back() >= stoppedAt + 1) stoppedAt = -1;
        pushedAgain = pushedAgain || way.back() < stoppedAt;
        ++nowMs;
    }
}

template <class State> bool StateMachine::is(const State &) { return nowMs < endMs; }

namespace forceLimit {
bool active() { return obstacle >= 0; }
bool takeYield() { return pressedMs >= noticeMs; }
bool yieldWaits() { return false; }
held_stroke::Carriage heldCarriage() { return {}; }
void endStroke(uint64_t owner, bool (*validator)(uint64_t)) {
    force_limit::endStroke(axis, 1000000, owner, validator, [] { vTaskDelay(1); return true; });
    stoppedAt = way.back();
}
}

namespace {

// Plays what an app sends for `ms` milliseconds.
void play(std::vector<Sent> sent, int ms) {
    toSend = std::move(sent);
    endMs = ms;
    streaming::startStreaming();
    while (nowMs < endMs + 1) vTaskDelay(1);
}

double at(int ms) { return way.at(ms); }
double lowest(int from, int to) { return *std::min_element(way.begin() + from, way.begin() + to); }
double highest(int from, int to) { return *std::max_element(way.begin() + from, way.begin() + to); }
double speedAt(int ms) { return std::fabs(at(ms + 1) - at(ms - 1)) * 500; }  // mm/s
#define EXPECT_AT(ms, where) TEST_ASSERT_DOUBLE_WITHIN(1.0, where, at(ms))
#define EXPECT_NO_OVERRUN(message) TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(2, axis.overrunSteps, message)

std::mt19937 generator;
int pick(int from, int to) { return from + static_cast<int>(generator() % (to - from + 1)); }

}  // namespace

void setUp() {
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([]() -> unsigned long { return nowMs; });
    axis = Axis{};
    stepper = &axis;
    calibration.isHomed = true;
    calibration.measuredStrokeSteps = travelSteps;
    settings = {};
    settings.speed = settings.stroke = settings.depth = settings.sensation = settings.buffer = 100;
    USE_LATENCY_COMPENSATION = false;
    obstacle = -1;
    nowMs = pressedMs = 0;
    stoppedAt = -1;
    pushedAgain = false;
    way.clear();
}
void tearDown() {}

// ------------------------------------------------- the first targets

// An app that kept its first targets until Streaming was open sends them all
// at once. Each one that turns back waits for the one before.
void test_the_first_targets_are_driven_one_after_the_other() {
    play({{0, "stream:20:500"}, {0, "stream:20:500"}, {0, "stream:80:250"}, {0, "stream:10:400"}}, 1500);
    EXPECT_AT(505, 20);
    EXPECT_AT(760, 80);
    EXPECT_AT(1165, 10);
    TEST_ASSERT_GREATER_THAN_DOUBLE(19.5, lowest(0, 700));
}

// Wherever the last mode left the carriage.
void test_the_first_target_can_lead_back_out() {
    axis.setCurrentPosition(-1400);  // at 30
    play({{0, "stream:80:400"}, {0, "stream:40:300"}}, 1000);
    EXPECT_AT(405, 80);
    EXPECT_AT(710, 40);
}

// ------------------------------------------------- a target instead of the running move

void test_without_the_word_a_move_back_waits() {
    play({{0, "stream:0:1000"}, {300, "stream:90:300"}}, 1600);
    EXPECT_AT(1005, 0);
    EXPECT_AT(1310, 90);
}

void test_now_turns_the_running_move_round() {
    play({{0, "stream:0:1000"}, {300, "stream:90:300:now"}}, 1600);
    TEST_ASSERT_GREATER_THAN_DOUBLE(at(300) - 3, lowest(300, 1600));
    EXPECT_AT(640, 90);
    EXPECT_AT(1600, 90);
}

// The buffer of the latency compensation runs 200 ms behind here. The new
// target doesn't wait for it.
void test_now_starts_a_new_rhythm() {
    USE_LATENCY_COMPENSATION = true;
    play({{0, "stream:50:300"}, {300, "stream:100:300"}, {600, "stream:50:300"}, {950, "stream:100:300:now"}}, 1500);
    TEST_ASSERT_GREATER_THAN_DOUBLE(at(950) - 10, lowest(950, 1500));
    EXPECT_AT(1295, 100);
}

// Sensation is the limit for new moves. The brake of the running one keeps at
// least the strength that the move was planned with.
void test_now_brakes_in_time_at_a_low_sensation() {
    play({{0, "stream:20:300"}, {150, "set:sensation:1"}, {160, "stream:90:900:now"}}, 1500);
    EXPECT_NO_OVERRUN("sensation 1");
}

void test_now_drops_every_target_that_waits() {
    play({{0, "stream:0:600"}, {100, "stream:50:200"}, {110, "stream:70:200"}, {150, "stream:100:300:now"}}, 1600);
    EXPECT_AT(500, 100);
    TEST_ASSERT_GREATER_THAN_DOUBLE(99.5, lowest(500, 1600));
}

void test_now_goes_on_the_same_way_without_a_stop() {
    play({{0, "stream:50:600"}, {300, "stream:0:500:now"}}, 1000);
    for (int ms = 200; ms < 600; ++ms) TEST_ASSERT_GREATER_THAN_DOUBLE(50, speedAt(ms));
    EXPECT_AT(805, 0);
}

// At 250 ms it is at 50 with 400 mm/s, and needs some 10 mm to stop.
void test_now_to_a_point_that_is_too_near_comes_back_to_it() {
    play({{0, "stream:0:500"}, {250, "stream:45:300:now"}}, 1000);
    TEST_ASSERT_GREATER_THAN_DOUBLE(38, lowest(250, 1000));
    EXPECT_AT(620, 45);
}

// The nearest or the deepest point was set (docs/stroke-points.md): a longer
// travel grows by 100 mm a second, also under targets that don't wait.
void test_now_does_not_run_ahead_of_a_travel_that_grows() {
    settings.depth = 20;
    settings.gradualTravel = true;
    play({{0, "stream:0:200"}, {300, "set:depth:100"}, {310, "stream:0:50:now"}, {600, "stream:0:50:now"}, {1300, "stream:0:300:now"}}, 1900);
    TEST_ASSERT_GREATER_THAN_DOUBLE(78, lowest(0, 600));
    TEST_ASSERT_GREATER_THAN_DOUBLE(49, lowest(600, 1300));
    EXPECT_AT(1295, 50);
    EXPECT_AT(1900, 0);
}

// A shorter travel counts at once, and the target that comes with it ends the
// move to the old end.
void test_now_ends_a_move_to_the_old_end_of_a_shorter_travel() {
    settings.gradualTravel = true;
    play({{0, "stream:0:1000"}, {200, "set:depth:30"}, {201, "stream:0:300:now"}}, 1200);
    TEST_ASSERT_GREATER_THAN_DOUBLE(69, lowest(0, 1200));
    EXPECT_AT(1200, 70);
}

// Also when the new move can't be driven: no time, or Speed 0.
void test_now_ends_the_running_move_in_any_case() {
    for (const bool paused : {false, true}) {
        for (const char *command : {"stream:0:0:now", "stream:90:0:now", "stream:0:500:now", "stream:90:500:now"}) {
            const bool noTime = std::string(command).find(":0:now") != std::string::npos;
            if (!paused && !noTime) continue;
            setUp();
            play({{0, "stream:0:1000"}, {290, paused ? "set:speed:0" : "set:speed:100"}, {300, command}}, 1500);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(3, at(300), at(345), command);
            TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(at(350), at(1500), command);
        }
    }
}

// ------------------------------------------------- the Force Limit

// Each stroke into something ends there, and the next target that leads back
// out takes the carriage along. No later one is lost.
void test_a_burst_into_an_obstacle() {
    obstacle = 40;
    play({{0, "stream:10:500"}, {0, "stream:90:400"}, {0, "stream:5:500"}, {0, "stream:0:300"}, {0, "stream:80:400"}}, 2500);
    TEST_ASSERT_GREATER_THAN_DOUBLE(28, lowest(0, 700));
    TEST_ASSERT_DOUBLE_WITHIN(1, 90, highest(400, 900));
    TEST_ASSERT_GREATER_THAN_DOUBLE(19, lowest(700, 1300));
    EXPECT_AT(1400, 80);
    EXPECT_AT(2500, 80);
}

// The word is no way round it.
void test_now_does_not_push_on_against_an_obstacle() {
    obstacle = 40;
    play({{0, "stream:10:500"}, {600, "stream:0:300:now"}, {900, "stream:5:0:now"}, {1000, "stream:70:300:now"}}, 1500);
    TEST_ASSERT_GREATER_THAN_DOUBLE(28, lowest(0, 1500));
    TEST_ASSERT_EQUAL_DOUBLE(at(500), at(1000));
    EXPECT_AT(1310, 70);
}

// Nor is a twitch of the slider. The carriage has to be a millimetre out
// before it may push again, not only on its way there.
void test_now_does_not_push_again_before_the_carriage_went_back() {
    obstacle = 40;
    play({{0, "stream:10:500"}, {600, "stream:45:300:now"}, {610, "stream:0:300:now"}, {900, "stream:45:300:now"},
          {1100, "stream:0:300:now"}}, 2000);
    TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE(at(600), lowest(600, 1100));
    TEST_ASSERT_LESS_THAN_DOUBLE(at(600) + 1, at(899));
    TEST_ASSERT_GREATER_THAN_DOUBLE(40, at(1100));
    TEST_ASSERT_DOUBLE_WITHIN(12, 40, lowest(1100, 2000));
}

// ------------------------------------------------- the drive guard

// It takes acceleration away while moves are running, and with it the brake.
// None of them ends past its target.
void test_a_burst_while_the_drive_guard_softens_the_moves() {
    play({{0, "stream:20:300"}, {0, "stream:20:300"}, {150, "guard:40"}, {160, "stream:19:300"}, {160, "stream:90:300"},
          {160, "stream:10:400"}, {900, "guard:100"}, {1000, "stream:0:300:now"}}, 2000);
    EXPECT_NO_OVERRUN("burst");
    EXPECT_AT(2000, 0);
}

// ------------------------------------------------- whatever an app sends

void test_random_streams_keep_to_their_targets() {
    generator.seed(3683);
    for (int run = 0; run < 300; ++run) {
        setUp();
        axis.setCurrentPosition(-20 * pick(0, 100));
        USE_LATENCY_COMPENSATION = pick(0, 1);
        std::vector<Sent> sent;
        int ms = 0;
        for (int i = 0; i < 30; ++i) {
            if (pick(0, 2) == 0) ms += pick(0, 500);  // or right after the last one
            if (pick(0, 5) == 0) sent.push_back({ms, "guard:" + std::to_string(pick(30, 100))});
            if (pick(0, 9) == 0) sent.push_back({ms, "set:speed:" + std::to_string(pick(5, 100))});
            if (pick(0, 9) == 0) sent.push_back({ms, "set:sensation:" + std::to_string(pick(5, 100))});
            sent.push_back({ms, "stream:" + std::to_string(pick(0, 100)) + ":" + std::to_string(pick(0, 700)) +
                                    (pick(0, 3) == 0 ? ":now" : "")});
        }
        // The last one has all the time it needs.
        const int last = pick(0, 100);
        for (const char *command : {"guard:100", "set:speed:100", "set:sensation:100"}) sent.push_back({ms, command});
        sent.push_back({ms, "stream:" + std::to_string(last) + ":600"});
        play(sent, ms + 25000);
        const std::string message = "run " + std::to_string(run);
        EXPECT_NO_OVERRUN(message.c_str());
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(0.1, last, at(endMs), message.c_str());
    }
}

// Stroke and Depth move the targets while the carriage is on its way, so it
// may have to come back. It never leaves the travel that homing measured, and
// never pushes again before it has gone back.
void test_random_streams_stay_inside_the_homed_travel() {
    generator.seed(2894);
    for (int run = 0; run < 300; ++run) {
        setUp();
        obstacle = pick(0, 1) ? pick(0, 90) : -1;
        std::vector<Sent> sent;
        int ms = 0;
        for (int i = 0; i < 40; ++i) {
            if (pick(0, 2) == 0) ms += pick(0, 500);
            const char *setting[] = {"guard:", "set:speed:", "set:sensation:", "set:stroke:", "set:depth:"};
            if (pick(0, 3) == 0) sent.push_back({ms, setting[pick(0, 4)] + std::to_string(pick(5, 100))});
            sent.push_back({ms, "stream:" + std::to_string(pick(0, 100)) + ":" + std::to_string(pick(0, 700)) +
                                    (pick(0, 3) == 0 ? ":now" : "")});
        }
        play(sent, ms + 5000);
        const std::string message = "run " + std::to_string(run);
        TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(0, lowest(0, endMs), message.c_str());
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(100, highest(0, endMs), message.c_str());
        TEST_ASSERT_FALSE_MESSAGE(pushedAgain, message.c_str());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_first_targets_are_driven_one_after_the_other);
    RUN_TEST(test_the_first_target_can_lead_back_out);
    RUN_TEST(test_without_the_word_a_move_back_waits);
    RUN_TEST(test_now_turns_the_running_move_round);
    RUN_TEST(test_now_starts_a_new_rhythm);
    RUN_TEST(test_now_brakes_in_time_at_a_low_sensation);
    RUN_TEST(test_now_drops_every_target_that_waits);
    RUN_TEST(test_now_goes_on_the_same_way_without_a_stop);
    RUN_TEST(test_now_to_a_point_that_is_too_near_comes_back_to_it);
    RUN_TEST(test_now_does_not_run_ahead_of_a_travel_that_grows);
    RUN_TEST(test_now_ends_a_move_to_the_old_end_of_a_shorter_travel);
    RUN_TEST(test_now_ends_the_running_move_in_any_case);
    RUN_TEST(test_a_burst_into_an_obstacle);
    RUN_TEST(test_now_does_not_push_on_against_an_obstacle);
    RUN_TEST(test_now_does_not_push_again_before_the_carriage_went_back);
    RUN_TEST(test_a_burst_while_the_drive_guard_softens_the_moves);
    RUN_TEST(test_random_streams_keep_to_their_targets);
    RUN_TEST(test_random_streams_stay_inside_the_homed_travel);
    return UNITY_END();
}
