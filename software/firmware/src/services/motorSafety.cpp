#include "motorSafety.h"

#include <Arduino.h>
#include <atomic>

#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "saved_pattern_library.h"
#include "services/feedbackTiming.h"
#include "services/led.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/stepper.h"
#include "step_dir_interlock.h"

namespace {
using step_dir_interlock::Fault;
using step_dir_interlock::State;

#ifdef OSSM_ALT
// No ENA line: the drive is live whenever powered, so pulses are the motion.
constexpr bool hasEnableLine = false;
#else
constexpr bool hasEnableLine = true;
#endif

portMUX_TYPE safetyMux = portMUX_INITIALIZER_UNLOCKED;
// Serializes motion commands with the stop flush. A stop revokes first, cuts
// output, then takes this mutex, so a command already in progress is flushed
// before the stop returns.
SemaphoreHandle_t commandMutex = nullptr;
std::atomic_bool initialized{false};
// Everything below is guarded by safetyMux.
homing_session::Gate homingSession;
uint64_t controlRevision = 0;
Fault latchedFault = Fault::None;
MotorSafetyStatus published;
#if OSSM_HAT_CLASSIC_DRIVER
// Freezes the UART reader's progress when another master's reads go stale.
uint32_t staleTripAt = 0;
OssmHatRxProgress rxAtTrip{};
#endif

bool outputsEnabled() {
    if (hasEnableLine) return digitalRead(Pins::Driver::motorEnablePin) == LOW;
    return stepper != nullptr && stepper->isRunning();
}

State interlockState() {
    return step_dir_interlock::evaluate(getOssmHatInterlockObservation());
}

bool latched() {
    portENTER_CRITICAL(&safetyMux);
    const bool result = latchedFault != Fault::None;
    portEXIT_CRITICAL(&safetyMux);
    return result;
}

// Homing and mode entry need the enable rule even while ENA is still low from
// an earlier home.
bool admitted() {
    return initialized.load() && stepper != nullptr && !latched() &&
           step_dir_interlock::mayEnable(interlockState());
}

bool ticketCurrentLocked(MotorHomingTicket ticket) {
    return homingSession.accepts(ticket) && latchedFault == Fault::None;
}

// Revokes a homing session and raises ENA. Pulses are flushed separately.
void revokeLocked() {
    if (homingSession.active()) {
        ++controlRevision;
        homingSession.cancel();
    }
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
}

void stopMotorNow() {
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
    if (stepper != nullptr) {
        stepper->forceStop();
        stepper->disableOutputs();
    }
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
}

// ENA is already high. Flush pulses once a command in progress has finished;
// the 5 ms monitor never waits for one.
void flushLatchedStop(TickType_t wait) {
    if (commandMutex == nullptr || xSemaphoreTake(commandMutex, wait) != pdTRUE) return;
    if (latched()) stopMotorNow();
    xSemaphoreGive(commandMutex);
}

void publishLocked(const step_dir_interlock::Observation &seen, State state, bool enabled) {
    published.ready = latchedFault == Fault::None && step_dir_interlock::mayEnable(state);
    published.outputsEnabled = enabled;
    published.latched = latchedFault != Fault::None;
    published.fault = static_cast<uint8_t>(latchedFault);
    published.interlock = static_cast<uint8_t>(state);
    published.hatDetected = seen.hatDetected;
    published.receiveOnly = seen.hatDetected && seen.receiveOnly;
    published.controlRevision = controlRevision;
}

void monitor(void *) {
    TickType_t wake = xTaskGetTickCount();
    State previous = State::NoHat;
    for (;;) {
        const auto seen = getOssmHatInterlockObservation();
        const State state = step_dir_interlock::evaluate(seen);
        const bool enabled = outputsEnabled();
        const Fault trip = enabled ? step_dir_interlock::faultWhileEnabled(state) : Fault::None;
        // Timing evidence only: which stage stopped if the HAT's readings age.
        OssmHatTelemetry sample;
        readOssmHatTelemetry(sample);
        const uint32_t now = millis();
        feedbackTimingObserve(now, seen.hatDetected, sample.sequence != 0 ? sample.updatedAtMs : 0);
        bool newlyLatched = false;
        portENTER_CRITICAL(&safetyMux);
        if (trip != Fault::None && latchedFault == Fault::None) {
            latchedFault = trip;
            newlyLatched = true;
#if OSSM_HAT_CLASSIC_DRIVER
            if (trip == Fault::TelemetryStale) {
                staleTripAt = millis();
                rxAtTrip = getOssmHatRxProgress();
            }
#endif
        }
        const bool faulted = latchedFault != Fault::None;
        if (faulted) revokeLocked();
        publishLocked(seen, state, enabled && !faulted);
        portEXIT_CRITICAL(&safetyMux);
        if (newlyLatched) feedbackTimingRefused(now, static_cast<uint8_t>(trip));
        if (faulted && stepper != nullptr && stepper->isRunning()) flushLatchedStop(0);
        // Another master may have moved the shaft before handing the drive
        // back: the count needs a re-anchor before the next motion.
        if (state == State::StepDir &&
            (previous == State::DriveInRs485 || previous == State::MonitorSilent))
            motorAnchorLost();
        previous = state;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

void report(void *) {
    uint8_t reported = 0;
    for (;;) {
        const auto status = getMotorSafetyStatus();
        if (!status.latched) {
            reported = 0;
        } else if (reported != status.fault) {
            flushLatchedStop(portMAX_DELAY);
            reported = status.fault;
            const char *reason = step_dir_interlock::reason(static_cast<Fault>(status.fault));
            calibration.isHomed = false;
            settings.speed = 0;
            settings.speedBLE = 0;
            errorState.message = reason;
            setHomingActive(false, false);
            setLEDStatusError();
            Serial.printf("RAD_GUARD fault=%u reason=%s; pulses stopped and ENA high, motor power remains connected\n",
                          status.fault, reason);
#if OSSM_HAT_CLASSIC_DRIVER
            portENTER_CRITICAL(&safetyMux);
            const uint32_t tripAt = staleTripAt;
            const auto rx = rxAtTrip;
            portEXIT_CRITICAL(&safetyMux);
            if (tripAt && status.fault == static_cast<uint8_t>(Fault::TelemetryStale))
                Serial.printf("RAD_GUARD_RX tripAt=%u pollAt=%u byteAt=%u publishAt=%u bytesSinceSample=%u crcSinceSample=%u\n",
                              tripAt, rx.pollAtMs, rx.byteAtMs, rx.publishAtMs,
                              rx.bytesSinceSample, rx.crcSinceSample);
#endif
            if (stateMachine != nullptr)
                stateMachine->process_event(MotorSafetyFault{status.controlRevision});
            else reported = 0;
        }
        feedbackTimingReportDue();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

bool enableOutputs(const MotorHomingTicket *ticket) {
    const State state = interlockState();
    portENTER_CRITICAL(&safetyMux);
    const bool allowed = initialized.load() && stepper != nullptr &&
        latchedFault == Fault::None && step_dir_interlock::mayEnable(state) &&
        (ticket ? homingSession.accepts(*ticket) : !homingSession.active()) &&
        homingSession.commandsReady();
    // FastAccelStepper's enableOutputs is only GPIO writes for these native
    // pins. Check and assert under the same lock as a fault.
    bool enabled = allowed && stepper->enableOutputs();
    if (!enabled) digitalWrite(Pins::Driver::motorEnablePin, HIGH);
    if (hasEnableLine) enabled = enabled && digitalRead(Pins::Driver::motorEnablePin) == LOW;
    portEXIT_CRITICAL(&safetyMux);
    return enabled;
}

void cancelAndFlush() {
    portENTER_CRITICAL(&safetyMux);
    ++controlRevision;
    published.controlRevision = controlRevision;
    const bool abandoned = homingSession.active();
    homingSession.beginCancel();
    if (abandoned) {
        calibration.isHomed = false;
        setHomingActive(false, false);
    }
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
    portEXIT_CRITICAL(&safetyMux);
    // A submission already in progress completes with ENA HIGH, then is
    // flushed before this stop returns.
    if (commandMutex != nullptr) xSemaphoreTake(commandMutex, portMAX_DELAY);
    stopMotorNow();
    portENTER_CRITICAL(&safetyMux);
    homingSession.finishCancel();
    portEXIT_CRITICAL(&safetyMux);
    if (commandMutex != nullptr) xSemaphoreGive(commandMutex);
}
}  // namespace

void initMotorSafety() {
    if (commandMutex != nullptr) return;
    commandMutex = xSemaphoreCreateMutex();
    stopMotorNow();
    const bool created = commandMutex != nullptr &&
        xTaskCreatePinnedToCore(monitor, "motorSafety", 4096, nullptr,
                                configMAX_PRIORITIES - 1, nullptr, 0) == pdPASS &&
        xTaskCreatePinnedToCore(report, "motorSafetyReport", 4096, nullptr, 2, nullptr, 0) == pdPASS;
    // Without its monitor the interlock cannot stop running pulses: refuse
    // every enable instead.
    initialized = created;
    if (!created) Serial.println("RAD_GUARD initialization failed; motor output remains disabled");
}

MotorSafetyStatus getMotorSafetyStatus() {
    portENTER_CRITICAL(&safetyMux);
    const auto status = published;
    portEXIT_CRITICAL(&safetyMux);
    return status;
}

bool motorSafetyEventCurrent(uint64_t revision) {
    portENTER_CRITICAL(&safetyMux);
    const bool current = revision == controlRevision;
    portEXIT_CRITICAL(&safetyMux);
    return current;
}

const char *motorSafetyReason() {
    const auto status = getMotorSafetyStatus();
    if (status.latched) return step_dir_interlock::reason(static_cast<Fault>(status.fault));
    return step_dir_interlock::reason(getOssmHatInterlockObservation());
}

bool motorSafetyCanEnableOutputs() {
    if (!initialized.load() || stepper == nullptr || latched()) return false;
    const State state = interlockState();
    return outputsEnabled() ? step_dir_interlock::mayContinue(state)
                            : step_dir_interlock::mayEnable(state);
}

bool enableMotorSafetyOutputs() { return enableOutputs(nullptr); }

bool enableMotorSafetyHomingOutputs(MotorHomingTicket ticket) {
    return runMotorHomingCommand(ticket, [&] { return enableOutputs(&ticket); });
}

bool motorHomingTicketCurrent(MotorHomingTicket ticket) {
    portENTER_CRITICAL(&safetyMux);
    const bool current = ticketCurrentLocked(ticket);
    portEXIT_CRITICAL(&safetyMux);
    return current;
}

bool motorHomingSessionActive() {
    portENTER_CRITICAL(&safetyMux);
    const bool active = homingSession.active();
    portEXIT_CRITICAL(&safetyMux);
    return active;
}

bool completeMotorHomingSession(MotorHomingTicket ticket) {
    portENTER_CRITICAL(&safetyMux);
    const bool current = ticketCurrentLocked(ticket);
    if (current) {
        calibration.isHomed = true;
        calibration.justHomed = true;
        homingSession.cancel();
    }
    portEXIT_CRITICAL(&safetyMux);
    return current;
}

MotorHomingTicket beginMotorHomingSession() {
    // Reserve intent before any mutex/task allocation can block. A Stop during
    // the following command flush invalidates this exact ticket permanently.
    portENTER_CRITICAL(&safetyMux);
    ++controlRevision;
    published.controlRevision = controlRevision;
    const auto ticket = homingSession.begin();
    calibration.isHomed = false;
    setHomingActive(true, false);
    digitalWrite(Pins::Driver::motorEnablePin, HIGH);
    portEXIT_CRITICAL(&safetyMux);
    runMotorHomingCommand(ticket, [] { stopMotorNow(); return true; });
    return ticket;
}

void cancelMotorHomingSession() { cancelAndFlush(); }

bool runMotorHomingCommand(MotorHomingTicket ticket, MotorHomingAction action, void *context) {
    if (commandMutex == nullptr || action == nullptr) return false;
    while (motorHomingTicketCurrent(ticket)) {
        if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(20)) != pdTRUE) continue;
        portENTER_CRITICAL(&safetyMux);
        const bool current = ticketCurrentLocked(ticket);
        const bool flushing = !homingSession.commandsReady();
        portEXIT_CRITICAL(&safetyMux);
        if (!current) { xSemaphoreGive(commandMutex); return false; }
        if (flushing) {
            xSemaphoreGive(commandMutex);
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        const bool result = action(context);
        const bool stillCurrent = motorHomingTicketCurrent(ticket);
        xSemaphoreGive(commandMutex);
        return result && stillCurrent;
    }
    return false;
}

bool commitMotorHomingState(MotorHomingTicket ticket, MotorHomingAction action, void *context) {
    portENTER_CRITICAL(&safetyMux);
    const bool result = action != nullptr && ticketCurrentLocked(ticket) &&
        homingSession.commit(ticket, [&] { return action(context); });
    portEXIT_CRITICAL(&safetyMux);
    return result;
}

bool motorSafetyBeginHomingPass(MotorHomingTicket ticket) {
    return motorHomingTicketCurrent(ticket) && admitted();
}

bool motorSafetyBeginNormalOperation(uint64_t expectedRevision) {
    if (!motorSafetyEventCurrent(expectedRevision)) return false;
    if (!admitted()) {
        errorState.message = motorSafetyReason();
        return false;
    }
    if (anchorMotorPosition(expectedRevision)) return true;
    // The count was lost and the encoder cannot restore it. Home again, as a
    // mode entered without a home does. Homing takes a new revision, so the
    // caller's fault event for this one is ignored.
    if (!calibration.isHomed && motorSafetyEventCurrent(expectedRevision) && stateMachine != nullptr)
        stateMachine->process_event(Home{});
    return false;
}

void disarmMotorSafety() { cancelAndFlush(); }

bool resetMotorSafetyAfterReview() {
    cancelAndFlush();
    if (stepper != nullptr && stepper->isRunning()) return false;
    portENTER_CRITICAL(&safetyMux);
    latchedFault = Fault::None;
#if OSSM_HAT_CLASSIC_DRIVER
    staleTripAt = 0;
#endif
    ++controlRevision;
    published.latched = false;
    published.fault = 0;
    published.controlRevision = controlRevision;
    portEXIT_CRITICAL(&safetyMux);
    return true;
}

// Serialize pattern submissions with the stop flush. A concurrent stop
// revokes first, cuts output, then takes this same mutex.
bool runMotorPatternCommand(uint64_t owner, MotorHomingAction action, void *context) {
    if (commandMutex == nullptr || xSemaphoreTake(commandMutex, portMAX_DELAY) != pdTRUE) return false;
    const bool allowed = motorSafetyEventCurrent(owner) && motorSafetyCanEnableOutputs() &&
                         !motorHomingSessionActive();
    const bool completed = allowed && action(context) && motorSafetyEventCurrent(owner);
    xSemaphoreGive(commandMutex);
    return completed;
}

bool runStoppedMotorStorage(MotorHomingAction action, void *context) {
    streaming::PatternStorageState state;
    state.homing = motorHomingSessionActive();
    state.pulsesRunning = stepper && stepper->isRunning();
    state.hasFeedback = ossmHatDetected();
    OssmHatTelemetry sample;
    state.fresh = state.hasFeedback && readOssmHatTelemetry(sample) &&
                  millis() - sample.updatedAtMs <= 100;
    state.speedRpm = sample.speedRpm;
    return state.stopped() && action(context);
}
