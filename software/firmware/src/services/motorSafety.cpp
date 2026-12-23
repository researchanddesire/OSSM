#include "motorSafety.h"

#include <Arduino.h>
#include <Preferences.h>
#include <soc/gpio_struct.h>

#include "constants/Config.h"
#include "constants/Pins.h"
#include "fast_code.h"
#include "motor_authority_logic.h"
#include "motor_feedback_logic.h"
#include "motor_safety_text.h"
#include "motor_supply.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "saved_pattern_library.h"
#include "services/communication/bench_rig.h"
#include "services/feedbackTiming.h"
#include "services/led.h"
#include "services/motorMotion.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
#include "services/priorityLoan.h"
#include "services/stepper.h"

namespace {
using step_dir_interlock::Fault;

#if OSSM_HAT_SERIAL_BACKEND
constexpr bool hasEnableLine = true;
#else
// The OSSM ALT's servo has no ENA line: it is on whenever it has power, and
// stopping the pulses is all that this board can do.
constexpr bool hasEnableLine = false;
#endif
static_assert(Pins::Driver::motorEnablePin >= 0 && Pins::Driver::motorEnablePin < 32,
              "cutOutput() writes the register of the first 32 pins");

// Held around every use of `authority`, together with the look at the servo
// that it judges (motor_authority_logic.h). Takes the HAT driver's lock inside.
portMUX_TYPE safetyMux = portMUX_INITIALIZER_UNLOCKED;
motor_authority::Authority authority;
// One motion command, or the flush of one stop, at a time. A stop first
// revokes and raises ENA, then waits here, so that a command which was already
// being given is flushed before the stop returns.
SemaphoreHandle_t commandMutex = nullptr;
// Stored by a firmware that moved this board's servo over RS-485: the board
// then does not move without its HAT, unless `hat off` says so. Nothing writes
// it any more.
bool hatRequired = false;

step_dir_interlock::Observation observe() {
    auto seen = getOssmHatInterlockObservation();
    seen.hatRequired = hatRequired;
    if (benchRigDeaf()) seen.telemetryFresh = false;   // bench only, never merged
    return seen;
}

// One register write: safe under a spinlock and at any priority. Disabling
// the output does not remove the motor's power.
inline void cutOutput() {
    if (hasEnableLine) GPIO.out_w1ts = 1UL << Pins::Driver::motorEnablePin;
}

bool outputEnabled() {
    return !hasEnableLine || digitalRead(Pins::Driver::motorEnablePin) == LOW;
}

MotorSafetyTexts textsFor(Fault fault, step_dir_interlock::State state, bool sharedBus) {
    if (fault != Fault::None)
        return {step_dir_interlock::reason(fault, sharedBus), motor_safety_text::forFault(fault),
                fault == Fault::TelemetryStale};
    return {step_dir_interlock::reason(state, sharedBus), motor_safety_text::forState(state),
            state == step_dir_interlock::State::MonitorSilent};
}

Fault latchedFault() {
    portENTER_CRITICAL(&safetyMux);
    const Fault fault = authority.fault();
    portEXIT_CRITICAL(&safetyMux);
    return fault;
}

void disableNow() {
    cutOutput();
    if (stepper != nullptr) {
        stepper->forceStop();
        if (hasEnableLine) stepper->disableOutputs();
    }
    cutOutput();
}

// Stops the pulses and stays until they are off for certain. The caller holds
// commandMutex, so no new target can come in between.
void stopPulsesForCertain() {
    if (!drawn_pattern::stopUntilIdle(disableNow, motorPulsesPlanned,
                                      [] { vTaskDelay(pdMS_TO_TICKS(1)); }))
        ESP_LOGE("Motor", "Pulses were still planned 10 ms after a stop");
}

// ENA is already HIGH. Flushes the pulses as soon as no command is being
// given, without ever waiting for one: the monitor calls this every 5 ms. A
// reset clears the fault under the same mutex, so a late call cannot stop what
// was started after it.
void flushLatchedStop() {
    // No mutex means that the start failed. Then no command can be given and
    // no reset clears the fault, but the pulses still have to stop.
    if (commandMutex != nullptr && xSemaphoreTake(commandMutex, 0) != pdTRUE) return;
    if (latchedFault() != Fault::None) disableNow();
    if (commandMutex != nullptr) xSemaphoreGive(commandMutex);
}

bool enableOutputs(const MotorHomingTicket *ticket) {
    portENTER_CRITICAL(&safetyMux);
    const auto seen = observe();
    const bool allowed = stepper != nullptr &&
        (ticket ? authority.mayEnable(seen, *ticket) : authority.mayEnable(seen));
    // FastAccelStepper's enableOutputs is only GPIO writes for these native
    // pins. Look and enable under the lock that every stop and fault takes.
    bool enabled = allowed && stepper->enableOutputs();
    if (!enabled) cutOutput();
    enabled = enabled && outputEnabled();
    portEXIT_CRITICAL(&safetyMux);
    return enabled;
}

void cancelAndFlush() {
    portENTER_CRITICAL(&safetyMux);
    if (authority.beginStop()) {
        calibration.isHomed = false;
        setHomingActive(false, false);
    }
    cutOutput();
    portEXIT_CRITICAL(&safetyMux);
    // This mutex never spans NVS, network shutdown, feedback waits or SML.
    if (commandMutex != nullptr) xSemaphoreTake(commandMutex, portMAX_DELAY);
    stopPulsesForCertain();
    portENTER_CRITICAL(&safetyMux);
    authority.finishStop();
    cutOutput();
    portEXIT_CRITICAL(&safetyMux);
    if (commandMutex != nullptr) xSemaphoreGive(commandMutex);
}

// The HAT shows the motor standing still for 100 ms: outputs off, no current,
// a healthy supply, and the servo under STEP/DIR control. False without a HAT.
bool provenStopped(uint64_t revision) {
    constexpr double countsPerMm = motor_feedback_logic::encoderCountsPerRevolution /
        (Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm);
    motor_feedback_logic::StationaryEncoderWindow still;
    const uint32_t started = millis();
    while (static_cast<uint32_t>(millis() - started) < 1000) {
        if (!motorSafetyEventCurrent(revision)) return false;
        OssmHatTelemetry sample;
        const bool quiet = getOssmHatStatus().startupReady && readOssmHatTelemetry(sample) &&
            static_cast<uint32_t>(millis() - sample.updatedAtMs) <= 100 &&
            sample.currentAmps < 0.5f && motor_supply::healthy(sample.voltageVolts) &&
            (sample.alarm == 0 || sample.alarm == 0x10) && !outputEnabled() &&
            step_dir_interlock::pulsesAllowed(step_dir_interlock::evaluate(observe()));
        if (!quiet) still.reset();
        else if (still.update(sample.sequence, sample.updatedAtMs, sample.positionCounts,
                              countsPerMm * 0.02, 100))
            return motorSafetyEventCurrent(revision);
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

#if OSSM_HAT_SERIAL_BACKEND
// The monitor calls little and never prints: about 0.8 KB at most. The report
// opens the error page itself: about 2.3 KB at most.
constexpr uint32_t monitorStackBytes = 2048;
constexpr uint32_t reportStackBytes = 3584;

// The HAT reader's progress when the servo's readings stopped (safetyMux).
uint32_t rxTripAt = 0;
OssmHatRxProgress rxAtTrip{};

// Looks every 5 ms, above every other task of core 0. ENA was lowered on the
// servo's word that it follows STEP/DIR; without that word the pulses stop. A
// servo in RS-485 control would otherwise store them for a later handback.
OSSM_FAST_CODE_WHOLE void monitor(void *) {
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        OssmHatTelemetry sample;
        readOssmHatTelemetry(sample);
        portENTER_CRITICAL(&safetyMux);
        const auto seen = observe();
        const uint32_t now = millis();
        const Fault found = authority.watch(seen, outputEnabled());
        if (found == Fault::TelemetryStale) {
            rxTripAt = now;
            rxAtTrip = getOssmHatRxProgress();
        }
        const bool faulted = authority.fault() != Fault::None;
        if (faulted) cutOutput();
        portEXIT_CRITICAL(&safetyMux);
        // Timing evidence only: which stage stopped if this sample ages.
        feedbackTimingObserve(now, seen.hatDetected, sample.sequence != 0 ? sample.updatedAtMs : 0);
        if (found != Fault::None) feedbackTimingRefused(now, static_cast<uint8_t>(found));
        if (faulted) flushLatchedStop();
        // A connecting MQTT client must not keep the readings waiting.
        priorityLoanLook();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(5));
    }
}

// Shows a latched fault. False when it has to be shown again: the state
// machine does not exist yet, or a stop came at this moment, which makes the
// event below one of the past.
bool announceFault(const MotorSafetyStatus &status) {
    const MotorSafetyTexts texts = textsFor(status.fault, status.interlock, status.receiveOnly);
    if (calibration.isHomed) {
        calibration.isHomed = false;
        logHomeDropped("motor-safety fault latched");
    }
    settings.speed = 0;
    settings.speedBLE = 0;
    errorState.set(texts.customer, texts.motorSilent);
    setHomingActive(false, false);
    setLEDStatusError();
    Serial.printf("RAD_GUARD fault=%u reason=%s; pulses stopped and ENA high, motor power remains connected\n",
                  static_cast<unsigned>(status.fault), texts.reason);
    if (status.fault == Fault::TelemetryStale) {
        portENTER_CRITICAL(&safetyMux);
        const uint32_t tripAt = rxTripAt;
        const auto rx = rxAtTrip;
        portEXIT_CRITICAL(&safetyMux);
        Serial.printf("RAD_GUARD_RX tripAt=%u pollAt=%u byteAt=%u publishAt=%u bytesSinceSample=%u crcSinceSample=%u\n",
                      tripAt, rx.pollAtMs, rx.byteAtMs, rx.publishAtMs,
                      rx.bytesSinceSample, rx.crcSinceSample);
    }
    if (stateMachine == nullptr) return false;
    stateMachine->process_event(MotorSafetyFault{status.controlRevision});
    return motorSafetyEventCurrent(status.controlRevision);
}

void report(void *) {
    Fault shown = Fault::None;
    for (;;) {
        if (latchedFault() != Fault::None) flushLatchedStop();
        const auto status = getMotorSafetyStatus();
        if (!status.latched) shown = Fault::None;
        else if (status.fault != shown && announceFault(status)) shown = status.fault;
        feedbackTimingReportDue();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
#endif
}  // namespace

void initMotorSafety() {
    static bool begun = false;
    if (begun) return;
    begun = true;
    commandMutex = xSemaphoreCreateMutex();
    Preferences prefs;
    if (prefs.begin("motorGuard", true)) {
        hatRequired = prefs.getBool("requireHat", false) && !ossmHatOff();
        prefs.end();
    }
    disableNow();
    bool watching = commandMutex != nullptr;
#if OSSM_HAT_SERIAL_BACKEND
    if (xTaskCreatePinnedToCore(monitor, "motorSafety", monitorStackBytes, nullptr,
                                configMAX_PRIORITIES - 1, nullptr, 0) != pdPASS) watching = false;
#endif
    portENTER_CRITICAL(&safetyMux);
    if (watching) authority.monitorStarted();
    portEXIT_CRITICAL(&safetyMux);
#if OSSM_HAT_SERIAL_BACKEND
    if (xTaskCreatePinnedToCore(report, "motorSafetyReport", reportStackBytes, nullptr, 2, nullptr, 0) != pdPASS) {
        // A fault that nobody can show is one that nobody can act on.
        portENTER_CRITICAL(&safetyMux);
        authority.trip(Fault::MonitorNotRunning);
        portEXIT_CRITICAL(&safetyMux);
        watching = false;
    }
#endif
    if (!watching) {
        disableNow();
        Serial.println("RAD_GUARD initialization failed; motor output remains disabled");
    }
}

MotorSafetyStatus getMotorSafetyStatus() {
    MotorSafetyStatus status;
    portENTER_CRITICAL(&safetyMux);
    const auto seen = observe();
    status.ready = stepper != nullptr && authority.mayMove(seen);
    status.outputsEnabled = outputEnabled();
    status.fault = authority.fault();
    status.controlRevision = authority.revision();
    portEXIT_CRITICAL(&safetyMux);
    status.latched = status.fault != Fault::None;
    status.interlock = step_dir_interlock::evaluate(seen);
    status.hatDetected = seen.hatDetected;
    status.receiveOnly = seen.hatDetected && seen.receiveOnly;
    return status;
}

bool motorSafetyEventCurrent(uint64_t revision) {
    portENTER_CRITICAL(&safetyMux);
    const bool current = authority.current(revision);
    portEXIT_CRITICAL(&safetyMux);
    return current;
}

MotorSafetyTexts motorSafetyTexts() {
    const auto status = getMotorSafetyStatus();
    return textsFor(status.fault, status.interlock, status.receiveOnly);
}

const char *motorSafetyReason() { return motorSafetyTexts().reason; }

bool motorSafetyCanEnableOutputs() {
    portENTER_CRITICAL(&safetyMux);
    const bool allowed = stepper != nullptr && authority.mayMove(observe());
    portEXIT_CRITICAL(&safetyMux);
    return allowed;
}

bool enableMotorSafetyOutputs() { return enableOutputs(nullptr); }

bool enableMotorSafetyHomingOutputs(MotorHomingTicket ticket) {
    return runMotorHomingCommand(ticket, [&] { return enableOutputs(&ticket); });
}

bool motorHomingTicketCurrent(MotorHomingTicket ticket) {
    portENTER_CRITICAL(&safetyMux);
    const bool current = authority.holds(ticket);
    portEXIT_CRITICAL(&safetyMux);
    return current;
}

OSSM_FAST_CODE bool motorHomingSessionActive() {
    portENTER_CRITICAL(&safetyMux);
    const bool active = authority.homing();
    portEXIT_CRITICAL(&safetyMux);
    return active;
}

bool completeMotorHomingSession(MotorHomingTicket ticket) {
    portENTER_CRITICAL(&safetyMux);
    const bool completed = authority.completeHome(ticket);
    if (completed) {
        calibration.isHomed = true;
        calibration.justHomed = true;
    }
    portEXIT_CRITICAL(&safetyMux);
    return completed;
}

MotorHomingTicket beginMotorHomingSession() {
    HomeDropLog dropLog("homing started");
    // Reserve intent before any mutex/task allocation can block. A Stop during
    // the following command flush invalidates this exact ticket permanently.
    portENTER_CRITICAL(&safetyMux);
    const auto ticket = authority.beginHome();
    calibration.isHomed = false;
    setHomingActive(true, false);
    cutOutput();
    portEXIT_CRITICAL(&safetyMux);
    runMotorHomingCommand(ticket, [] { stopPulsesForCertain(); return true; });
    return ticket;
}

void cancelMotorHomingSession() { cancelAndFlush(); }

bool runMotorHomingCommand(MotorHomingTicket ticket, MotorHomingAction action, void *context) {
    if (commandMutex == nullptr || action == nullptr) return false;
    while (motorHomingTicketCurrent(ticket)) {
        if (xSemaphoreTake(commandMutex, pdMS_TO_TICKS(20)) != pdTRUE) continue;
        portENTER_CRITICAL(&safetyMux);
        const bool current = authority.holds(ticket);
        const bool stopping = authority.stopping();
        portEXIT_CRITICAL(&safetyMux);
        if (!current) { xSemaphoreGive(commandMutex); return false; }
        if (stopping) {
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
    const bool result = action != nullptr && authority.holds(ticket) && action(context);
    portEXIT_CRITICAL(&safetyMux);
    return result;
}

bool motorSafetyBeginNormalOperation(uint64_t expectedRevision) {
    portENTER_CRITICAL(&safetyMux);
    const auto seen = observe();
    const Fault fault = authority.fault();
    const bool current = authority.current(expectedRevision);
    const bool begun = stepper != nullptr && authority.beginPlay(expectedRevision, seen);
    portEXIT_CRITICAL(&safetyMux);
    if (current && !begun) {
        // From the look that refused it: a later one may find nothing wrong.
        const MotorSafetyTexts texts =
            textsFor(fault, step_dir_interlock::evaluate(seen), seen.receiveOnly);
        ESP_LOGE("Motor", "The mode may not use the motor: %s", texts.reason);
        errorState.set(texts.customer, texts.motorSilent);
    }
    return begun;
}

void disarmMotorSafety() { cancelAndFlush(); }

bool resetMotorSafetyAfterReview() {
    cancelAndFlush();
    const uint64_t revision = getMotorSafetyStatus().controlRevision;
    if (!provenStopped(revision)) return false;
    // Without the mutex nothing is proven either: no start, no stepper.
    if (commandMutex == nullptr || xSemaphoreTake(commandMutex, portMAX_DELAY) != pdTRUE) return false;
    portENTER_CRITICAL(&safetyMux);
    const bool cleared = authority.reset(revision);
    portEXIT_CRITICAL(&safetyMux);
    xSemaphoreGive(commandMutex);
    return cleared;
}

// Serialize pattern submissions and the modes' targets with the stop flush. A
// concurrent stop revokes first, cuts output, then takes this same mutex.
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
    state.hasFeedback = getOssmHatStatus().detected;
    OssmHatTelemetry sample;
    state.fresh = state.hasFeedback && readOssmHatTelemetry(sample) &&
                  millis() - sample.updatedAtMs <= 100;
    state.speedRpm = sample.speedRpm;
    return state.stopped() && action(context);
}
