// The simulated OSSM of test_guarded_moves (its clock, the real pulse library,
// the real motorMotion.cpp), with the real loop of Simple Penetration on it.

#include "../test_guarded_moves/ossm.cpp"

#include "mode.h"

// ----------------------------------- what the loop asks of the firmware

#define ESP_LOGV(...) ((void)0)
using TaskFunction_t = void (*)(void *);
inline void vTaskDelete(TaskHandle_t) {}

// services/stepper.h
#define SOFTWARE_STEPPER_H
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine };
MotionAxis *stepper = nullptr;
void stepperTranslateFrame(StepperFrame) {}
bool enableMotorOutputs() { return true; }

// services/tasks.h
#define OSSM_SOFTWARE_TASKS_H
namespace Tasks {
TaskHandle_t runSimplePenetrationTaskH = nullptr;
bool startOperation(TaskFunction_t task, const char *name, uint32_t stackSize, TaskHandle_t *handle, void *context) {
    return xTaskCreatePinnedToCore(task, name, stackSize, context, 1, handle, 0) == pdPASS;
}
}  // namespace Tasks

// services/communication: only included.
#define OSSM_NIMBLE_H
#define OSSM_COMMUNICATION_QUEUE_H

// ossm/state/state.h
#define OSSM_STATE_STATE_H
#include "boost/sml.hpp"
#include "ossm/Events.h"
struct {
    bool plays = false, stops = false;
    // The loop asks this at the start of a pass, right after it asked for the
    // owner.
    template <class State>
    bool is(const State &) {
        if (stops) {
            stops = false;
            ++owner;
            stepper->stopMove();
        }
        return plays;
    }
    template <class Event>
    void process_event(const Event &) {}
} simulatedStates, *stateMachine = &simulatedStates;

#include "ossm/state/settings.h"
SettingPercents settings{};

#include "force_limit_logic.h"
#include "services/forceLimit.h"
namespace forceLimit {
bool pressed = false, waits = true;
bool takeYield() { return std::exchange(pressed, false); }
bool yieldWaits() { return waits; }
void endStroke(uint64_t revision, bool (*validator)(uint64_t)) {
    force_limit::endStroke(*stepper, static_cast<uint32_t>(ossm::maxAcceleration), revision, validator, [] {
        vTaskDelay(1);
        return true;
    });
}
}  // namespace forceLimit

bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() {
    MotorSafetyStatus status;
    status.controlRevision = owner;
    return status;
}

// ------------------------------------------------------------ the real loop

#include "../../src/ossm/simple_penetration/simple_penetration.cpp"

namespace ossm {
namespace {
void endTask() {
    if (strokingTask == nullptr) return;
    strokingTask->end();
    strokingTask.reset();
}
}  // namespace

SimplePenetration::SimplePenetration(double strokeMm) {
    endTask();  // a check that failed leaves its test at once
    stepper = &begin();
    play(strokeMm, 0);
}

SimplePenetration::SimplePenetration(double strokeMm, double percent) { play(strokeMm, percent); }

void SimplePenetration::play(double strokeMm, double percent) {
    settings = {};
    settings.speed = static_cast<float>(percent);
    settings.stroke = 100;
    calibration.measuredStrokeSteps = static_cast<float>(strokeMm * stepsPerMm);
    calibration.isForward = true;
    session.strokeCount = 0;
    simulatedStates.plays = true;
    simple_penetration::startSimplePenetration();
    runMs(10);
}

SimplePenetration::~SimplePenetration() {
    endTask();
    stepper->forceStop();
    runMs(20);
}

void SimplePenetration::speed(double percent) { settings.speed = static_cast<float>(percent); }
void SimplePenetration::stroke(double percent) { settings.stroke = static_cast<float>(percent); }
int SimplePenetration::strokes() const { return session.strokeCount; }
void SimplePenetration::press(bool waits) {
    forceLimit::pressed = true;
    forceLimit::waits = waits;
}
void SimplePenetration::stopInNextPass() { simulatedStates.stops = true; }

double outMm() { return -carriageMm(); }

}  // namespace ossm
