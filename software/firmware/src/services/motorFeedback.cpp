#include "motorFeedback.h"

#include "services/ossmHat.h"

#if OSSM_HAT_CLASSIC_DRIVER

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <esp_log.h>

#include "constants/Config.h"
#include "motor_feedback_logic.h"
#include "ossm/state/calibration.h"
#include "services/ossmHat.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "step_anchor.h"

namespace {

constexpr uint32_t stoppedSampleWaitMs = 300;
// The final STEP can precede shaft rest: a resting encoder stays within half
// a native step.
constexpr double halfStepCounts =
    motor_feedback_logic::encoderCountsPerRevolution / (2.0 * Config::Driver::motorStepPerRevolution);
constexpr float keepoutMm = Config::Advanced::strokeZeroOffsetMm;
constexpr float millimetersPerRevolution =
    Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

struct Reference {
    bool polarityKnown = false;
    int8_t encoderToNativeSign = 0;
    uint32_t polarityContinuity = 0;
    bool homeKnown = false;
    int32_t homeEncoder = 0;
    uint32_t homeContinuity = 0;
    bool passStarted = false;
    int32_t passEncoder = 0;
    int32_t passCommand = 0;
    uint32_t passContinuity = 0;
};

Reference reference;
portMUX_TYPE referenceMux = portMUX_INITIALIZER_UNLOCKED;
// The count is pending a re-anchor while these differ.
std::atomic<uint32_t> anchorLosses{0}, anchorResolved{0};

void invalidateHome() {
    portENTER_CRITICAL(&referenceMux);
    reference.homeKnown = false;
    portEXIT_CRITICAL(&referenceMux);
}

bool readFreshTelemetry(OssmHatTelemetry &sample) {
    if (ossmHatDetected() && readOssmHatTelemetry(sample)) return true;
    // A disconnected/restarted motor may have a different encoder origin.
    // Never revive its previous home anchor merely because replies resume.
    invalidateHome();
    return false;
}

enum class StoppedSample { Fresh, SettledHome };

bool captureStoppedSample(OssmHatTelemetry &sample, int32_t &command,
                          StoppedSample mode = StoppedSample::Fresh) {
    if (!ossmHatDetected() || stepper == nullptr || stepper->isRunning() ||
        stepperFrame != StepperFrame::Native)
        return false;

    command = stepper->getCurrentPosition();
    const uint32_t started = millis();
    motor_feedback_logic::StationaryEncoderWindow window;
    uint32_t continuity = 0;
    while (static_cast<uint32_t>(millis() - started) < stoppedSampleWaitMs) {
        if (stepper->isRunning() || stepper->getCurrentPosition() != command ||
            stepperFrame != StepperFrame::Native)
            return false;
        if (readOssmHatTelemetry(sample)) {
            const uint32_t sinceStopped = sample.updatedAtMs - started;
            if (sinceStopped != 0 && sinceStopped < 0x80000000U) {
                if (mode == StoppedSample::Fresh) return true;
                if (sample.continuity != continuity) {
                    window.reset();
                    continuity = sample.continuity;
                }
                // Anchor home after at least 60 ms inside half a native step.
                if (window.update(sample.sequence, sample.updatedAtMs, sample.positionCounts, halfStepCounts, 60))
                    return true;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

// Waits up to 300 ms for idle pulses and an encoder within half a step for
// 60 ms. `sample` is the last reading seen.
bool waitForRest(OssmHatTelemetry &sample) {
    motor_feedback_logic::StationaryEncoderWindow window;
    uint32_t continuity = 0;
    const uint32_t started = millis();
    do {
        if (stepper->isRunning() || !readOssmHatTelemetry(sample)) {
            window.reset();
        } else {
            if (sample.continuity != continuity) {
                window.reset();
                continuity = sample.continuity;
            }
            if (window.update(sample.sequence, sample.updatedAtMs, sample.positionCounts, halfStepCounts, 60))
                return true;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    } while (static_cast<uint32_t>(millis() - started) < stoppedSampleWaitMs);
    return false;
}

bool measuredPositionMm(float &position) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample)) return false;

    portENTER_CRITICAL(&referenceMux);
    const Reference saved = reference;
    portEXIT_CRITICAL(&referenceMux);
    if (!saved.homeKnown || !saved.polarityKnown) return false;
    if (sample.continuity != saved.homeContinuity) {
        // The service observes every frame, including outages entirely
        // between two low-rate BLE/MQTT reads. Such an outage can reset the
        // motor's absolute counter, so the old anchor cannot be reused.
        invalidateHome();
        return false;
    }

    const double nativeMm = motor_feedback_logic::nativePositionMm(
        sample.positionCounts, saved.homeEncoder, saved.encoderToNativeSign,
        millimetersPerRevolution);
    position = static_cast<float>(motor_feedback_logic::positionInFrameMm(
        nativeMm, stepperFrame == StepperFrame::StrokeEngine, keepoutMm));
    return std::isfinite(position);
}

}  // namespace

float getMotorPositionMm() {
    float measured;
    if (measuredPositionMm(measured)) return measured;
    return stepper == nullptr ? 0.0f
                             : static_cast<float>(stepper->getCurrentPosition()) /
                                   Config::Driver::stepsPerMM;
}

bool motorPositionUsesRs485() {
    float measured;
    return measuredPositionMm(measured);
}

bool readMotorCurrentAmps(float &amps) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample) || !std::isfinite(sample.currentAmps) ||
        sample.currentAmps < 0)
        return false;
    amps = sample.currentAmps;
    return true;
}

bool readMotorVoltageVolts(float &volts) {
    OssmHatTelemetry sample;
    if (!readFreshTelemetry(sample) || !std::isfinite(sample.voltageVolts) ||
        sample.voltageVolts < 0)
        return false;
    volts = sample.voltageVolts;
    return true;
}

bool beginMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    if (!commitMotorHomingState(ticket, [] {
        portENTER_CRITICAL(&referenceMux);
        reference.homeKnown = false;
        reference.passStarted = false;
        portEXIT_CRITICAL(&referenceMux);
        // Homing rebuilds the count from the stops.
        anchorResolved = anchorLosses.load();
        return true;
    })) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command)) return false;
    // Capture waits for a new physical sample. Publish only if its original
    // request still owns homing after that wait (including Stop -> new Home).
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        reference.passEncoder = sample.positionCounts;
        reference.passCommand = command;
        reference.passContinuity = sample.continuity;
        reference.passStarted = true;
        portEXIT_CRITICAL(&referenceMux);
        return true;
    });
}

bool finishMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    Reference start;
    if (!commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        start = reference;
        reference.passStarted = false;
        portEXIT_CRITICAL(&referenceMux);
        return true;
    }) || !start.passStarted) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command)) return false;
    if (sample.continuity != start.passContinuity) {
        commitMotorHomingState(ticket, [] {
            portENTER_CRITICAL(&referenceMux);
            reference.polarityKnown = false;
            reference.homeKnown = false;
            portEXIT_CRITICAL(&referenceMux);
            return true;
        });
        return false;
    }
    const int8_t learned = motor_feedback_logic::learnNativePolarity(
        start.passEncoder, sample.positionCounts, start.passCommand, command,
        Config::Driver::motorStepPerRevolution,
        5.0 * Config::Driver::stepsPerMM);
    if (learned == 0) return false;
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        const bool consistent = !reference.polarityKnown ||
            reference.encoderToNativeSign == learned;
        reference.polarityKnown = consistent;
        reference.encoderToNativeSign = consistent ? learned : 0;
        reference.polarityContinuity = consistent ? sample.continuity : 0;
        reference.homeKnown = false;
        portEXIT_CRITICAL(&referenceMux);
        return consistent;
    });
}

bool rebaseMotorFeedbackAtHome(homing_session::Ticket ticket) {
    if (!commitMotorHomingState(ticket, [] { invalidateHome(); return true; })) return false;
    OssmHatTelemetry sample;
    int32_t command;
    if (!captureStoppedSample(sample, command, StoppedSample::SettledHome) || command != 0) return false;
    return commitMotorHomingState(ticket, [&] {
        portENTER_CRITICAL(&referenceMux);
        reference.homeEncoder = sample.positionCounts;
        reference.homeContinuity = sample.continuity;
        reference.homeKnown = reference.polarityKnown &&
            reference.polarityContinuity == sample.continuity;
        const bool valid = reference.homeKnown;
        portEXIT_CRITICAL(&referenceMux);
        return valid;
    });
}

void motorAnchorLost() {
    portENTER_CRITICAL(&referenceMux);
    const bool referenced = reference.homeKnown && reference.polarityKnown;
    portEXIT_CRITICAL(&referenceMux);
    if (referenced) ++anchorLosses;
    else calibration.isHomed = false;
}

bool motorAnchorPending() { return anchorLosses.load() != anchorResolved.load(); }

bool anchorMotorPosition(uint64_t owner) {
    if (stepper == nullptr) return false;
    const uint32_t losses = anchorLosses.load();
    portENTER_CRITICAL(&referenceMux);
    const Reference saved = reference;
    portEXIT_CRITICAL(&referenceMux);

    step_anchor::Inputs in;
    in.reference = {saved.homeKnown && saved.polarityKnown, saved.homeContinuity,
                    saved.homeEncoder, saved.encoderToNativeSign};
    in.countTrusted = losses == anchorResolved.load();
    OssmHatTelemetry sample;
    in.settled = in.reference.valid && waitForRest(sample);
    in.sampleFresh = in.settled && static_cast<uint32_t>(millis() - sample.updatedAtMs) <= 100;
    in.sampleContinuity = sample.continuity;
    in.sampleCounts = sample.positionCounts;
    in.pulsesIdle = !stepper->isRunning();
    in.nativeSteps = stepperNativePosition();
    in.travelSteps = static_cast<int32_t>(calibration.measuredStrokeSteps);
    in.toleranceSteps = static_cast<int32_t>(Config::Hat::reanchorToleranceMm * Config::Driver::stepsPerMM);
    const auto result = step_anchor::decide(in, Config::Hat::countsPerPulse);

    switch (result.decision) {
        case step_anchor::Decision::Keep:
            return true;
        case step_anchor::Decision::Reanchor: {
            const bool applied = runMotorPatternCommand(owner, [&] {
                if (stepper->isRunning()) return false;
                stepperSetNativePosition(result.nativeSteps);
                return true;
            });
            if (!applied) return in.countTrusted;
            ESP_LOGI("MotorFeedback", "Re-anchored the pulse count from %ld to %ld native steps",
                     static_cast<long>(in.nativeSteps), static_cast<long>(result.nativeSteps));
            anchorResolved = losses;
            return true;
        }
        case step_anchor::Decision::Rehome:
            break;
    }
    calibration.isHomed = false;
    anchorResolved = losses;
    return false;
}

#else
#include <cmath>
#include "ossm/state/calibration.h"
#include "services/motor.h"
#include "services/motorSafety.h"

// ALT retains the existing telemetry reader and STEP/DIR coordinate model.
float getMotorPositionMm() { return motor::getPositionMm(); }
bool motorPositionUsesRs485() { return motor::hasHat(); }
bool readMotorCurrentAmps(float &amps) {
    if (!motor::hasHat()) return false;
    amps = motor::getCurrent();
    return std::isfinite(amps) && amps >= 0;
}
bool readMotorVoltageVolts(float &volts) {
    if (!motor::hasHat()) return false;
    volts = motor::getVoltage();
    return std::isfinite(volts) && volts >= 0;
}
bool beginMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
bool finishMotorFeedbackHomingPass(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
bool rebaseMotorFeedbackAtHome(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}
// ALT pairs readings with its own pulse counter: a lost count needs a home.
void motorAnchorLost() { calibration.isHomed = false; }
bool motorAnchorPending() { return false; }
bool anchorMotorPosition(uint64_t) { return true; }
#endif
