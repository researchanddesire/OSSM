// What a session of Stroke Engine plays. The mode's real task
// (stroke_engine.cpp) drives a stand-in for the engine, with the real patterns.

#include <ArduinoFake.h>
#undef abs
#undef round
#include <unity.h>

#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "Strings.h"
#include "mode_start.h"
#include "pattern.h"
#include "structs/SettingPercents.h"

using namespace fakeit;
using std::abs;

SettingPercents settings{};

namespace {
constexpr int patternCount =
    sizeof(ui::strings::strokeEngineNames) / sizeof(ui::strings::strokeEngineNames[0]);

// What the person does, asked at every wait of the mode's loop. The session
// ends with false.
std::function<bool()> person;
bool plays = false;
}  // namespace

// ------------------------------------------- what the task asks of the firmware

using TaskHandle_t = void *;
using TaskFunction_t = void (*)(void *);
using TickType_t = uint32_t;
#define configMINIMAL_STACK_SIZE 768
#define tskIDLE_PRIORITY 0
#define pdPASS 1
#define pdMS_TO_TICKS(ms) (ms)
#undef ESP_LOGD
#define ESP_LOGD(...) ((void)0)
#undef ESP_LOGE
#define ESP_LOGE(...) ((void)0)
inline void vTaskDelete(TaskHandle_t) {}
inline void vTaskDelay(uint32_t) { plays = plays && person(); }
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskDelayUntil(TickType_t *, TickType_t) {}
inline int xTaskCreatePinnedToCore(TaskFunction_t, const char *, uint32_t, void *, int,
                                   TaskHandle_t *, int) {
    return pdPASS;
}

// services/stepper.h and utils/StrokeEngineHelper.h: the engine keeps its
// pattern from one session to the next.
#define SOFTWARE_STEPPER_H
#define STROKE_ENGINE_HELPER_H
#include "constants/Config.h"
struct machineGeometry {
    float physicalTravel, keepoutBoundary;
};
struct motorProperties {
} servoMotor;
struct {
    int32_t getCurrentPosition() { return 0; }
} motor, *stepper = &motor;
enum class StepperFrame { Native, StrokeEngine } stepperFrame = StepperFrame::Native;
void stepperTranslateFrame(StepperFrame) {}
bool isChangeSignificant(float before, float now) { return before != now; }
float calculateSensation(float percent) { return percent * 2 - 100; }

enum { READY, PATTERN };
struct {
    std::unique_ptr<Pattern> pattern{new SimpleStroke("Simple Stroke")};
    int state = READY;
    std::string firstPlayed;
    std::function<void()> whileSettingPattern;

    std::string playing() const { return state == PATTERN ? pattern->getName() : ""; }

    bool setPattern(Pattern *next, bool) {
        pattern.reset(next);
        if (const auto then = std::exchange(whileSettingPattern, nullptr)) then();
        return true;
    }
    bool startPatternForOwner(uint64_t) {
        state = PATTERN;
        if (firstPlayed.empty()) firstPlayed = pattern->getName();
        return true;
    }
    void stopMotionForOwner(uint64_t) { state = READY; }
    int getState() const { return state; }

    bool bindMotionOwner(uint64_t, bool (*)(uint64_t)) { return true; }
    template <class... Any>
    void setStrokeYield(Any...) {}
    bool prepare() { return true; }
    template <class Motor>
    void begin(machineGeometry *, motorProperties *, Motor *) {}
    void thisIsHome(float, bool) {}
    void setSpeed(float, bool) {}
    void setStroke(float, bool) {}
    void setDepth(float, bool) {}
    void setWindow(float, float, float, bool) {}
    void setSensation(float, bool) {}
} Stroker;

// services/tasks.h: the mode's task runs until its session ends.
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
TaskHandle_t runStrokeEngineTaskH = nullptr;
constexpr int operationTaskCore = 0;
mode_start::State modeStart = mode_start::State::Ready;
bool startOperation(TaskFunction_t task, const char *, uint32_t, TaskHandle_t *, void *context) {
    task(context);
    return true;
}
}  // namespace Tasks

// ossm/OSSM.h, ossm/pages/pairing.h, services/communication/mqtt.h
#define OSSM_SOFTWARE_OSSM_H
#define OSSM_PAGES_PAIRING_H
#define LOCKBOX_MQTT_H
#include <mqtt_client.h>
struct {
    String getCurrentState(bool) { return ""; }
} device, *ossm = &device;
namespace pages {
bool isOssmPaired() { return false; }
}  // namespace pages
bool mqttConnected = false;
esp_mqtt_client_handle_t mqttClient = nullptr;
String mqttTopic() { return ""; }

#include "constants/UserConfig.h"
float UserConfig::mqttPublishFrequencyHz = 1;

// ossm/state
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
#include "ossm/Events.h"
struct {
    template <class State>
    bool is(const State &) { return plays; }
    template <class Event>
    void process_event(const Event &) {}
} simulatedStates, *stateMachine = &simulatedStates;

#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
BLEState bleState;
CalibrationState calibration{};

#include "services/forceLimit.h"
namespace forceLimit {
bool takeYield() { return false; }
bool yieldWaits() { return false; }
held_stroke::Carriage heldCarriage() { return {}; }
}  // namespace forceLimit

#include "services/motorSafety.h"
bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
bool motorSafetyCanEnableOutputs() { return true; }
bool motorSafetyEventCurrent(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() { return {}; }

#include "ossm/streaming/drawn_pattern.h"
streaming::PlayWindow streaming::playWindow() { return {settings.stroke, settings.depth, false}; }

#include "../../src/ossm/stroke_engine/stroke_engine.cpp"

// ------------------------------------------------------------------ the tests

namespace {
std::string shown() { return ui::strings::strokeEngineNames[static_cast<int>(settings.pattern)]; }

void choose(int pattern) { settings.pattern = static_cast<StrokePatterns>(pattern); }

// A session as the mode opens it: the speed is 0 and the pattern stays. The
// speed goes up at the first wait, then `then` is asked at every wait.
void play(std::function<bool()> then) {
    settings.speed = 0;
    Stroker.firstPlayed.clear();
    bool turnedUp = false;
    person = [&] {
        settings.speed = 20;
        if (turnedUp) return then();
        turnedUp = true;
        return true;
    };
    plays = true;
    stroke_engine::startStrokeEngine();
}
}  // namespace

void setUp() {
    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    Stroker.whileSettingPattern = nullptr;
    choose(0);
    play([] { return false; });
}
void tearDown() {}

void test_session_plays_the_pattern_chosen_before_it() {
    for (int pattern = 0; pattern < patternCount; ++pattern) {
        choose(pattern);
        play([] { return false; });
        TEST_ASSERT_EQUAL_STRING(shown().c_str(), Stroker.firstPlayed.c_str());
    }
}

void test_pattern_chosen_during_play_is_played() {
    int pattern = 0;
    play([&pattern] {
        TEST_ASSERT_EQUAL_STRING(shown().c_str(), Stroker.playing().c_str());
        choose(++pattern % patternCount);
        return pattern <= patternCount;
    });
    TEST_ASSERT_EQUAL(patternCount + 1, pattern);
}

void test_pattern_chosen_while_another_one_is_set_is_played() {
    int waits = 0;
    play([&waits] {
        if (++waits == 1) {
            choose(2);
            Stroker.whileSettingPattern = [] { choose(4); };
        }
        return waits < 4;
    });
    TEST_ASSERT_EQUAL_STRING("Deeper", shown().c_str());
    TEST_ASSERT_EQUAL_STRING(shown().c_str(), Stroker.pattern->getName());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_session_plays_the_pattern_chosen_before_it);
    RUN_TEST(test_pattern_chosen_during_play_is_played);
    RUN_TEST(test_pattern_chosen_while_another_one_is_set_is_played);
    return UNITY_END();
}
