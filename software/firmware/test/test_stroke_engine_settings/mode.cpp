// The simulated OSSM of test_guarded_moves (its clock, the real pulse library,
// the real motorMotion.cpp and StrokeEngine.cpp), with the real play loop of
// Stroke Engine on it.

#include "../test_guarded_moves/ossm.cpp"

#include "mode.h"

// ----------------------------------- what the loop asks of the firmware

#define ESP_LOGD(...) ((void)0)
using TaskFunction_t = void (*)(void *);
inline void vTaskDelete(TaskHandle_t) {}
inline void vTaskDelayUntil(TickType_t *, TickType_t) {}

// services/stepper.h
#define SOFTWARE_STEPPER_H
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine } stepperFrame = StepperFrame::Native;
MotionAxis *stepper = nullptr;
void stepperTranslateFrame(StepperFrame) {}
#define Stroker (*ossm::engine)

// utils/StrokeEngineHelper.h
#define STROKE_ENGINE_HELPER_H
#include "constants/Config.h"
motorProperties servoMotor{ossm::maxSpeed / ossm::stepsPerMm, ossm::maxAcceleration / ossm::stepsPerMm, ossm::stepsPerMm};
bool isChangeSignificant(float before, float now) { return before != now; }
float calculateSensation(float percent) { return percent * 2 - 100; }

// services/tasks.h: the loop's task runs until its session ends.
#define OSSM_SOFTWARE_TASKS_H
#include "mode_start.h"
namespace Tasks {
TaskHandle_t runStrokeEngineTaskH = nullptr;
mode_start::State modeStart = mode_start::State::Ready;
bool startOperation(TaskFunction_t task, const char *, uint32_t, TaskHandle_t *, void *context) {
    task(context);
    return true;
}
}  // namespace Tasks

// ossm/OSSM.h, ossm/session_reporter.h
#define OSSM_SOFTWARE_OSSM_H
#include "ossm/session_reporter.h"
void session_reporter::count(uint64_t) {}

// ossm/state
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
#include "ossm/Events.h"
struct {
    bool plays = false;
    template <class State>
    bool is(const State &) { return plays; }
    template <class Event>
    void process_event(const Event &) {}
} simulatedStates, *stateMachine = &simulatedStates;

#include "ossm/state/ble.h"
BLEState bleState;  // a remote is connected
SettingPercents settings{};

#include "services/forceLimit.h"
namespace forceLimit {
bool takeYield() { return ossm::takeYield(); }
bool yieldWaits() { return ossm::yieldWaits(); }
held_stroke::Carriage heldCarriage() { return ossm::heldCarriage(); }
}  // namespace forceLimit

bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() {
    MotorSafetyStatus status;
    status.controlRevision = owner;
    return status;
}

// ------------------------------------------------------------ the real loop

#include "../../src/ossm/stroke_engine/stroke_engine.cpp"

namespace ossm {
namespace {
bool bodyHolds = false;
}  // namespace

void playStrokeEngine(const std::function<bool(bool)> &person) {
    begin();
    stepper = &steppedAxis;
    calibration.measuredStrokeSteps = static_cast<float>(travelMm * stepsPerMm);
    engine = std::make_unique<StrokeEngine>();
    held = false;
    bodyHolds = true;
    simulatedStates.plays = bleState.hasActiveConnection = true;
    everyMs = [&person] {
        bodyMm = bodyHolds ? 60 + 5 * std::sin(nowMs() / 700.0) : 1e9;
        simulatedStates.plays = simulatedStates.plays && person(playLoopWaits);
    };
    stroke_engine::startStrokeEngine();
    endStrokes();
}

void bodyGivesWay() { bodyHolds = false; }

}  // namespace ossm
