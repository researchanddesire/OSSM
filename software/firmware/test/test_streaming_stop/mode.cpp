// The simulated OSSM of test_guarded_moves (its clock, the real pulse library,
// the real motorMotion.cpp), with the real loop of Streaming on it.

#include "../test_guarded_moves/ossm.cpp"

#include <chrono>

#include "mode.h"

// ----------------------------------- what the loop asks of the firmware

#define ESP_LOGD(...) ((void)0)
#define ESP_LOGI(...) ((void)0)
#define configMINIMAL_STACK_SIZE 768
inline void vTaskDelete(TaskHandle_t) {}

// The loop takes its time from here.
namespace std::chrono {
struct simulated_clock {
    using duration = std::chrono::milliseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<simulated_clock>;
    static constexpr bool is_steady = true;
    static time_point now() { return time_point(duration(nowMs())); }
};
}  // namespace std::chrono
#define steady_clock simulated_clock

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
constexpr int stepperCore = 1, streamingPriority = 21;
bool startOperation(void (*task)(void *), const char *name, uint32_t stackSize, TaskHandle_t *, void *context, int,
                    int) {
    static TaskHandle_t handle;
    return xTaskCreatePinnedToCore(task, name, stackSize, context, 1, &handle, stepperCore) == pdPASS;
}
}  // namespace Tasks

// services/board.h
#define OSSM_SOFTWARE_BOARD_H
bool USE_LATENCY_COMPENSATION = false;

// services/communication/nimble.h: only included.
#define OSSM_NIMBLE_H

// ossm/state/state.h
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

#include "ossm/state/settings.h"
SettingPercents settings{};

#include "services/communication/queue.h"
TargetQueue targetQueue;

// No force limit, and no drawing plays.
#include "drawn_hold_logic.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/forceLimit.h"
namespace forceLimit {
bool active() { return false; }
bool takeYield() { return false; }
bool yieldWaits() { return false; }
held_stroke::Carriage heldCarriage() { return {}; }
void endStroke(uint64_t, bool (*)(uint64_t)) {}
}  // namespace forceLimit
namespace streaming {
void setDrawnPatternReady(uint64_t, bool, const char *) {}
uint32_t patternServiceMicros() { return 0; }
bool serviceDrawnPattern(uint64_t, uint32_t, bool *, uint32_t *) { return false; }
void loadDrawnPattern(const drawn_hold::Load &) {}
}  // namespace streaming

bool motorSafetyBeginNormalOperation(uint64_t) { return true; }
MotorSafetyStatus getMotorSafetyStatus() {
    MotorSafetyStatus status;
    status.controlRevision = owner;
    return status;
}

// ------------------------------------------------------------ the real loop

using std::max;
using std::min;
#include "../../src/ossm/streaming/streaming.cpp"

namespace ossm {

Streaming::Streaming() {
    stepper = &begin();
    settings = {};
    settings.speed = settings.stroke = settings.depth = settings.sensation = 100;
    calibration.isHomed = true;
    calibration.measuredStrokeSteps = static_cast<float>(100 * stepsPerMm);
    simulatedStates.plays = true;
    streaming::startStreaming();
    runMs(10);
}

Streaming::~Streaming() { leave(); }

void Streaming::leave() {
    if (strokingTask == nullptr) return;
    strokingTask->end();
    strokingTask.reset();
    stepper->forceStop();
    runMs(20);
}

void Streaming::send(int position, int timeMs) {
    targetQueue.push({static_cast<uint8_t>(position), static_cast<uint16_t>(timeMs), std::chrono::steady_clock::now()},
                     true);
}
void Streaming::speed(double percent) { settings.speed = static_cast<float>(percent); }
void Streaming::depth(double percent) { settings.depth = static_cast<float>(percent); }
void Streaming::stroke(double percent) { settings.stroke = static_cast<float>(percent); }
void Streaming::sensation(double percent) { settings.sensation = static_cast<float>(percent); }

double outMm() { return -carriageMm(); }

}  // namespace ossm
