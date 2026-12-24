#include "stepper.h"

#include "constants/Config.h"
#include "services/motorSafety.h"
#include "services/motorMotion.h"

FastAccelStepperEngine stepperEngine = FastAccelStepperEngine();
MotionAxis *stepper = nullptr;
class StrokeEngine Stroker;
StepperFrame stepperFrame = StepperFrame::Native;

void stepperTranslateFrame(StepperFrame to) {
    if (stepperFrame == to) return;
    if (stepper == nullptr) return;
    // Mirror map between the two frames. The keepout must match
    // strokingMachine.keepoutBoundary (6 mm) in stroke_engine.cpp.
    constexpr int32_t keepoutSteps =
        static_cast<int32_t>(6.0f * Config::Driver::stepsPerMM);
    stepper->setCurrentPosition(
        -(stepper->getCurrentPosition() + keepoutSteps));
    stepperFrame = to;
}

namespace {
constexpr uint32_t disableHoldMs = 600;
uint32_t disableHoldStartedAt = 0;
bool disableHoldPending = false;
}  // namespace

void finishStepperDisableHold() {
    while (disableHoldPending && millis() - disableHoldStartedAt < disableHoldMs)
        vTaskDelay(pdMS_TO_TICKS(5));
    disableHoldPending = false;
}

void initStepper() {
    stepperEngine.init();
    auto *pulseStepper = stepperEngine.stepperConnectToPin(Pins::Driver::motorStepPin);
    // FastAccelStepper queues 20 ms of steps ahead by default, and a stop or
    // a new move only changes the steps after that queue: a Stop at full
    // speed ran on at speed for about 16 ms before it began to brake. Its
    // documentation gives 8 ms (two fill cycles) for faster reaction.
    if (pulseStepper != nullptr) pulseStepper->setForwardPlanningTimeInMs(8);
    stepper = pulseStepper == nullptr ? nullptr : initializeMotorMotion(pulseStepper);
    if (stepper) {
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
#ifndef OSSM_ALT
        stepper->setEnablePin(Pins::Driver::motorEnablePin, true);
#endif
        stepper->setAutoEnable(false);
    }

#ifndef OSSM_ALT
    // Classic V2 has an ENA output; ALT has no physical enable wire.
    // The drive is held disabled for 600 ms before anything may enable it.
    // The wait itself is finishStepperDisableHold(), after the rest of board
    // start-up, so the search for an OSSM HAT runs during it, not after it.
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
    disableHoldStartedAt = millis();
    disableHoldPending = true;
#endif
    // The motor stays disabled until the appropriate motion mode has passed
    // its safety gate. A reboot must not energize it during HAT discovery.
    Stroker.setOutputGuard(motorSafetyCanEnableOutputs, enableMotorOutputs);
    // Its task stays once Stroke Engine has played. Created at boot it does
    // not have to find room beside an update check or a pairing round, which
    // held a start up for 6.7 s (rad-app#2972).
    Stroker.prepare();
}

bool enableMotorOutputs() {
    return enableMotorSafetyOutputs();
}
