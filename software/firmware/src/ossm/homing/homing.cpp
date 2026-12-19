#include "homing.h"

#include "Strings.h"
#include "belt_scan_logic.h"
#include "home_reference_logic.h"
#include "homing_logic.h"
#include "motor_feedback_logic.h"
#include "motor_supply.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "constants/UserConfig.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/state.h"
#include "services/boardSupply.h"
#include "services/forceLimit.h"
#include "services/communication/mqtt.h"
#include "services/led.h"
#include "services/motor.h"
#include "services/stepper.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/feedbackTiming.h"
#include "services/motorSafety.h"
#include "services/tasks.h"
#include "utils/analog.h"

#include <esp_heap_caps.h>
#include <new>
#include <atomic>
#include <cmath>

namespace sml = boost::sml;
using namespace sml;

namespace homing {

namespace {

// Set when a homing pass stopped on a skipping belt; read when homing ends.
std::atomic<bool> beltSlipped{false};

// Board current sensor (CSENSE) read fast for the seek: `reads` ADC reads
// back to back, no task delay, as percent of the 12-bit range (the units of
// motor::getCurrent). motor::getCurrent averages 50 reads with a 1 ms delay
// each, so it gave one reading per ~50 ms; at 25 mm/s the command ran
// 1.0 to 1.4 mm into the stop before the trip was seen (bench, 2026-12-13).
float fastBoardPercent(int reads = 16) {
    uint32_t sum = 0;
    for (int i = 0; i < reads; ++i) sum += analogRead(Pins::Driver::currentSensorPin);
    return 100.0f * static_cast<float>(sum) / static_cast<float>(reads) / 4096.0f;
}

// Stop on contact with no decel ramp. stopMove() ramps down at the homing
// acceleration and lets FastAccelStepper finish its queued commands, so the
// command kept going 35 to 60 ms after the trip (0.85 to 1.55 mm overrun on
// the bench, 2026-12-13). On STEP/DIR this drops the queued pulses at once and
// keeps the count of pulses already sent. Serial (Modbus) motion keeps its own
// guarded stop.
void hardStopOnContact(bool serialMotion) {
    if (serialMotion) {
        stepper->stopMove();
        return;
    }
    stepper->forceStopAndNewPosition(stepper->getCurrentPosition());
}

// Idle board reading for this pass, taken at rest before the seek.
float boardIdle = 0;

struct HomingTaskContext {
    MotorHomingTicket ticket;
    uint8_t pass;
    bool useHat;
    // False for STEP/DIR motion, including a receive-only HAT whose bus
    // another master guards: its telemetry is used, its transmitter is not.
    bool serialMotion;
};

bool mqttPausedForHoming = false;
SemaphoreHandle_t mqttMutex = nullptr;
std::atomic_bool taskCreationFailed{false};

void failHoming(const HomingTaskContext &context, const char *message, bool rs485 = false) {
    ESP_LOGE("Homing", "Pass %u failed (%s): %s", context.pass,
             context.useHat ? "HAT" : "current sensor", message);
    if (!commitMotorHomingState(context.ticket, [&] {
        digitalWrite(Pins::Driver::motorEnablePin, HIGH);
        calibration.isHomed = false;
        calibration.justHomed = false;
        calibration.measuredStrokeSteps = 0;
        setHomingActive(false, false);
        return true;
    })) return;
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->forceStop();
        stepper->disableOutputs();
        digitalWrite(Pins::Driver::motorEnablePin, HIGH);
        return true;
    })) return;
    // SML validates the same ticket again while processing the event. Cleanup
    // from an obsolete task cannot fail or stop a newer home.
    stateMachine->process_event(HomingFailed{context.ticket, message, rs485});
}

// Why the last HAT sample could not be used. hatSampleReady() records it, and
// failHatSample() turns it into the homing error, so a drive alarm is not
// reported as lost feedback. Only the homing task writes it.
struct HatSampleProblem {
    enum class Kind : uint8_t { None, NoReading, Stale, DriveAlarm } kind = Kind::None;
    uint32_t ageMs = 0;
    uint16_t alarm = 0;
};
HatSampleProblem lastHatProblem;

// A bad reading fails homing only once readings have stayed bad this long
// (several HAT polls), so one lost reply or a one-poll alarm word on an end
// stop hit does not stop the run (Alex, 2026-12-15).
constexpr uint32_t hatRetryMs = 300;
bool hatBad = false;
uint32_t hatBadSinceMs = 0;

// The HAT's own supply reading is not checked: an end stop hit sags a 19 V
// supply to 15-16 V for a moment (bench, 2026-12-15), and the drive raises
// its own alarm if its supply really fails. The board's own measurement warns
// about a missing supply (services/boardSupply.h).
bool hatSampleReady(OssmHatTelemetry &sample) {
    using Kind = HatSampleProblem::Kind;
    HatSampleProblem problem;
    if (!readOssmHatTelemetry(sample)) {
        problem.kind = Kind::NoReading;
    } else if (static_cast<uint32_t>(millis() - sample.updatedAtMs) > 100) {
        problem.kind = Kind::Stale;
        problem.ageMs = static_cast<uint32_t>(millis() - sample.updatedAtMs);
    } else if (sample.alarm != 0 && sample.alarm != 0x10) {
        problem.kind = Kind::DriveAlarm;
        problem.alarm = sample.alarm;
    }
    lastHatProblem = problem;
    return problem.kind == Kind::None;
}

enum class HatCheck : uint8_t { Ready, Retry, Failed };

// hatSampleReady() with the retry window: Retry while readings have been bad
// for less than hatRetryMs (the caller goes on without this reading), Failed
// after.
HatCheck checkHatSample(OssmHatTelemetry &sample) {
    if (hatSampleReady(sample)) {
        hatBad = false;
        return HatCheck::Ready;
    }
    const uint32_t now = millis();
    if (!hatBad) {
        hatBad = true;
        hatBadSinceMs = now;
    }
    return static_cast<uint32_t>(now - hatBadSinceMs) < hatRetryMs ? HatCheck::Retry
                                                                   : HatCheck::Failed;
}

// Fails the run with the reason the last hatSampleReady() call gave (the
// error page copies the text). A board that reads its supply low says so
// too: the drive is most likely unpowered.
void failHatSample(const HomingTaskContext &context) {
    using Kind = HatSampleProblem::Kind;
    static char text[160];
    const HatSampleProblem problem = lastHatProblem;
    int used = 0;
    switch (problem.kind) {
        case Kind::DriveAlarm:
            used = snprintf(text, sizeof(text), "Motor drive alarm 0x%02X. Turn the motor power off and on.",
                            static_cast<unsigned>(problem.alarm));
            break;
        case Kind::Stale:
            used = snprintf(text, sizeof(text),
                            "OSSM HAT feedback lost (no reading for %u ms). Check motor power and RS485.",
                            static_cast<unsigned>(problem.ageMs));
            break;
        default:
            used = snprintf(text, sizeof(text), "OSSM HAT feedback lost. Check motor power and RS485.");
            break;
    }
    if (boardSupply::low() && used > 0 && used < static_cast<int>(sizeof(text)))
        snprintf(text + used, sizeof(text) - used, " Board reads %.1f V: is the DC supply plugged in?",
                 boardSupply::volts());
    failHoming(context, text, true);
}

// At rest: waits out the retry window for a usable reading.
bool waitHatSample(const HomingTaskContext &context, OssmHatTelemetry &sample) {
    for (;;) {
        const HatCheck check = checkHatSample(sample);
        if (check == HatCheck::Ready) return true;
        if (check == HatCheck::Failed) {
            failHatSample(context);
            return false;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

bool submitMove(const HomingTaskContext &context, int32_t target, bool markMotion) {
    return runMotorHomingCommand(context.ticket, [&] {
        if (markMotion && !motorSafetyBeginHomingMotion(context.ticket)) return false;
        return stepper->moveTo(target, false) == 0;
    });
}

bool moveAndWait(const HomingTaskContext &context, int32_t target, bool markMotion = false) {
    if (!submitMove(context, target, markMotion)) return false;
    bool safetyBad = false;
    uint32_t safetyBadSinceMs = 0;
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        if (context.useHat) {
            OssmHatTelemetry sample;
            if (checkHatSample(sample) == HatCheck::Failed) {
                failHatSample(context);
                return false;
            }
            // The guard's refusal gets the same retry window.
            if (motorSafetyCanEnableOutputs()) {
                safetyBad = false;
            } else if (!safetyBad) {
                safetyBad = true;
                safetyBadSinceMs = millis();
            } else if (static_cast<uint32_t>(millis() - safetyBadSinceMs) >= hatRetryMs) {
                failHoming(context, motorSafetyReason(), context.useHat);
                return false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return motorHomingTicketCurrent(context.ticket);
}

// A reading taken at rest at least settleMs after `since`, the moment the
// last move ended. False without one inside the wait.
bool settledHatSample(const HomingTaskContext &context, uint32_t since,
                      OssmHatTelemetry &sample) {
    constexpr uint32_t settleMs = 150;
    constexpr uint32_t waitMs = 600;
    while (static_cast<uint32_t>(millis() - since) < waitMs) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        if (hatSampleReady(sample)) {
            const uint32_t after = sample.updatedAtMs - since;
            if (after >= settleMs && after < 0x80000000U) return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

#if OSSM_HAT_SERIAL_BACKEND
// The drive's following error at rest, in millimetres (the target's place
// minus the carriage's, positive where the encoder counts up), from a full
// register read taken at least settleMs after `since`. As the bus's master
// this board asks for that read at once; on a bus another master owns it
// waits for that master's (at least one every two seconds).
bool settledFollowingError(const HomingTaskContext &context, uint32_t since, float &errorMm) {
    constexpr uint32_t settleMs = 150;
    constexpr uint32_t waitMs = 2500;
    uint32_t askedAt = 0;
    bool asked = false;
    while (static_cast<uint32_t>(millis() - since) < waitMs) {
        if (!motorHomingTicketCurrent(context.ticket)) return false;
        OssmHatDriveConfig config;
        if (readOssmHatDriveConfig(config)) {
            const uint32_t after = config.observedAtMs - since;
            if (after >= settleMs && after < 0x80000000U) {
                const uint8_t *words =
                    config.frame + 3 + 2 * homing_logic::followingErrorRegister;
                const int32_t counts = homing_logic::followingErrorCounts(
                    static_cast<uint16_t>((words[0] << 8) | words[1]),
                    static_cast<uint16_t>((words[2] << 8) | words[3]));
                errorMm = static_cast<float>(
                    counts / (Config::Hat::countsPerPulse * Config::Driver::stepsPerMM));
                return true;
            }
        }
        const uint32_t now = millis();
        if (static_cast<uint32_t>(now - since) >= settleMs &&
            (!asked || static_cast<uint32_t>(now - askedAt) >= 100)) {
            requestOssmHatDriveConfigRead();
            asked = true;
            askedAt = now;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}
#else
bool settledFollowingError(const HomingTaskContext &, uint32_t, float &) { return false; }
#endif

// A servo left pressing on a stop (it keeps its STEP target through a
// processor restart) would be read as an end stop on the pass's first sample.
// Take its target back to where the carriage stands, by the drive's own
// following error (homing_logic::RestUnload). A carriage that reads free at
// rest costs nothing here. Returns false when the run has failed or is no
// longer current.
bool unloadRestingPress(const HomingTaskContext &context) {
    OssmHatTelemetry sample;
    if (!waitHatSample(context, sample)) return false;
    homing_logic::RestUnload unload(Config::Hat::homingCurrentAmps);
    if (!unload.loaded(sample.currentAmps)) return motorHomingTicketCurrent(context.ticket);
    using Action = homing_logic::RestUnload::Action;
    const float restAmps = sample.currentAmps;
    float restErrorMm = NAN;
    const int32_t origin = stepper->getCurrentPosition();
    // The first look may be any full read from now on: nothing has moved.
    uint32_t since = millis() - 150;
    for (;;) {
        float errorMm = 0;
        if (unload.needsError()) {
            if (!settledFollowingError(context, since, errorMm)) {
                failHoming(context, "OSSM HAT feedback lost. Check motor power and RS485.", true);
                return false;
            }
            if (std::isnan(restErrorMm)) restErrorMm = errorMm;
        }
        const auto step = unload.next(sample.currentAmps, errorMm);
        if (step.action == Action::Proceed) {
            if (unload.wasPressed())
                ESP_LOGW("Homing", "Pass %u: motor was pressing at rest (%.2f A, its target %.2f mm "
                         "past the carriage); now %.2f A with the target moved %.2f mm.",
                         context.pass, restAmps, restErrorMm, sample.currentAmps, step.offsetMm);
            return motorHomingTicketCurrent(context.ticket);
        }
        if (step.action == Action::Fail) {
            ESP_LOGE("Homing", "Pass %u: motor still pressing at rest (%.2f A and %.2f mm at first, "
                     "%.2f A and %.2f mm now, target moved %.2f mm).", context.pass, restAmps,
                     restErrorMm, sample.currentAmps, errorMm, step.offsetMm);
            failHoming(context, "Motor is pressing on something and could not be freed. "
                                "Turn the motor power off and on.", true);
            return false;
        }
        // Native pulses count the encoder up (Config::Hat::countsPerPulse),
        // so the offset is in native steps as it stands; RestUnload turns it
        // round on a machine that shows otherwise.
        const int32_t target = origin +
            static_cast<int32_t>(lroundf(step.offsetMm * Config::Driver::stepsPerMM));
        if (!moveAndWait(context, target, true)) {
            failHoming(context, motorSafetyReason(), context.useHat);
            return false;
        }
        since = millis();
        if (!settledHatSample(context, since, sample)) {
            failHatSample(context);
            return false;
        }
    }
}

bool pauseMqttForHoming(MotorHomingTicket ticket) {
    if (mqttMutex == nullptr) return false;
    while (xSemaphoreTake(mqttMutex, pdMS_TO_TICKS(20)) != pdTRUE)
        if (!motorHomingTicketCurrent(ticket)) return false;
    if (!motorHomingTicketCurrent(ticket)) {
        xSemaphoreGive(mqttMutex);
        return false;
    }
    if (!mqttPausedForHoming) {
        // Held even before the client exists, so MQTT cannot come up while
        // this run homes. May block; never owns a motion lock.
        mqttPause();
        mqttPausedForHoming = true;
    }
    xSemaphoreGive(mqttMutex);
    return motorHomingTicketCurrent(ticket);
}

void resumeMqttAfterHoming() {
    if (mqttMutex == nullptr) return;
    xSemaphoreTake(mqttMutex, portMAX_DELAY);
    // A new home can own the pause even while an older SDK stop call returns.
    if (!motorHomingSessionActive() && mqttPausedForHoming) {
        mqttPausedForHoming = false;
        mqttResume();  // MQTT starts again unless a TLS job still holds it
    }
    xSemaphoreGive(mqttMutex);
}

bool prepareHoming(const HomingTaskContext &context) {
    // A serial target can still be decelerating after output disable. Frame
    // translation/direction changes require fresh stationary encoder data.
    const uint32_t waitingAt = millis();
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket) || millis() - waitingAt >= 200)
            return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!runMotorHomingCommand(context.ticket, [&] {
        if (!stepper->isRunning()) stepperTranslateFrame(StepperFrame::Native);
        stepper->setAcceleration(1000_mm);
        stepper->setSpeedInHz(30_mm);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        return true;
    })) return false;
    float offset = 0;
    if (!context.useHat) {
        offset = getAnalogAveragePercent(SampleOnPin{Pins::Driver::currentSensorPin, 1000});
        boardIdle = offset;
    } else {
        // The fast board trip runs beside the HAT's on STEP/DIR too.
        float sum = 0;
        for (int i = 0; i < 32; ++i) {
            sum += fastBoardPercent(16);
            vTaskDelay(1);
        }
        boardIdle = sum / 32.0f;
    }
    return commitMotorHomingState(context.ticket, [&] {
        setHomingActive(true, false);
        calibration.isHomed = false;
        calibration.isForward = true;  // preserve the legacy next-stroke direction
        calibration.measuredStrokeSteps = 0;
        if (!context.useHat) calibration.currentSensorOffset = offset;
        return true;
    });
}

enum class RetouchResult { Touched, NoContact, Aborted };

// Backs 3 mm off the stop just found and creeps back at 6 mm/s until the
// homing limit trips again. `second` is where the command stood once it had
// stopped. Aborted: the pass was cancelled or failed (already reported).
RetouchResult retouchSlowly(const HomingTaskContext &context, int16_t sign, int32_t &second) {
    const int32_t first = stepper->getCurrentPosition();
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->setSpeedInHz(30_mm);
        return true;
    })) return RetouchResult::Aborted;
    if (!moveAndWait(context, first - sign * static_cast<int32_t>(3_mm), true)) {
        if (motorHomingTicketCurrent(context.ticket)) failHoming(context, motorSafetyReason(), context.useHat);
        return RetouchResult::Aborted;
    }
    vTaskDelay(pdMS_TO_TICKS(150));
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->setSpeedInHz(6_mm);
        return true;
    })) return RetouchResult::Aborted;
    if (!submitMove(context, first + sign * static_cast<int32_t>(6_mm), true)) {
        if (motorHomingTicketCurrent(context.ticket)) failHoming(context, motorSafetyReason(), context.useHat);
        return RetouchResult::Aborted;
    }
    bool tripped = false;
    float previousBoardRise = 0;
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket)) return RetouchResult::Aborted;
        const float boardRise = fastBoardPercent() - boardIdle;
        tripped = std::min(boardRise, previousBoardRise) > Config::Driver::sensorlessCurrentLimit;
        previousBoardRise = boardRise;
        if (context.useHat) {
            OssmHatTelemetry sample;
            const HatCheck check = checkHatSample(sample);
            if (check == HatCheck::Failed) {
                failHatSample(context);
                return RetouchResult::Aborted;
            }
            // Without a reading this time the board's trip alone decides.
            if (check == HatCheck::Ready)
                tripped = tripped ||
                          homing_logic::isCurrentOverLimit(sample.currentAmps, 0, Config::Hat::homingCurrentAmps);
        }
        if (tripped) {
            if (!runMotorHomingCommand(context.ticket, [&] {
                hardStopOnContact(context.serialMotion);
                return true;
            })) return RetouchResult::Aborted;
            break;
        }
        vTaskDelay(1);
    }
    const uint32_t stoppingAt = millis();
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(context.ticket)) return RetouchResult::Aborted;
        if (millis() - stoppingAt >= 1000) break;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    second = stepper->getCurrentPosition();
    return tripped ? RetouchResult::Touched : RetouchResult::NoContact;
}

void runHomingPass(const HomingTaskContext &context) {
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!pauseMqttForHoming(context.ticket)) {
        failHoming(context, "Could not prepare homing network resources.");
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!prepareHoming(context)) {
        failHoming(context, "Motor did not become stationary before homing setup.");
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
#ifdef AJ_DEVELOPMENT_HARDWARE
    if (!runMotorHomingCommand(context.ticket, [] {
        stepper->forceStopAndNewPosition(0);
        stepperFrame = StepperFrame::Native;
        return true;
    })) return;
    stateMachine->process_event(HomingPassDone{context.ticket, context.pass});
    return;
#endif
    if (!motorSafetyBeginHomingPass(context.pass, context.ticket)) {
        failHoming(context, motorSafetyReason(), context.useHat);
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    // STEP/DIR with an OSSM HAT steps a servo that was left pressing on a
    // stop off it before the pass (unloadRestingPress). Not under the onboard
    // guard: it accepts one approach and one retreat per pass, and judges a
    // loaded rest itself.
    const bool unloadsFirst = context.useHat && !context.serialMotion &&
                              !getMotorSafetyStatus().required;
    if (context.useHat) {
        // The Force Limit may have left the servo's output capped (a restart
        // during play, or a new home after it). Finding the end stops takes
        // the servo's whole output.
        if (!forceLimit::releaseDriveCap(1500)) {
            failHoming(context, "Motor force cap could not be reset. Turn the motor power off and on.", true);
            return;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        // A pass that unloads first takes its start reading further down,
        // once the carriage stands free.
        OssmHatTelemetry sample;
        if (!waitHatSample(context, sample)) return;
        if (!unloadsFirst && !beginMotorFeedbackHomingPass(context.ticket)) {
            failHoming(context, "OSSM HAT feedback unavailable. Check motor power and RS485.", true);
            return;
        }
    } else if (ossmHatDetected()) {
        failHoming(context, "OSSM HAT appeared during homing setup. Request a new home.", true);
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!enableMotorSafetyHomingOutputs(context.ticket)) {
        failHoming(context, motorSafetyReason(), context.useHat);
        return;
    }
    if (unloadsFirst) {
        if (!unloadRestingPress(context)) return;
        if (!beginMotorFeedbackHomingPass(context.ticket)) {
            failHoming(context, "OSSM HAT feedback unavailable. Check motor power and RS485.", true);
            return;
        }
    }
    const bool backward = context.pass == 2;
    const float parkExtensionMm = UserConfig::afterHomingPositionMm.load();
    const int16_t sign = backward ? 1 : -1;
    const int32_t target = round(sign * Config::Driver::maxStrokeSteps);
    if (!submitMove(context, target, true)) {
        failHoming(context, motorSafetyReason(), context.useHat);
        return;
    }
    const TickType_t started = xTaskGetTickCount();
    auto timedOut = [started] {
        return homing_logic::isHomingTimedOut(
            (xTaskGetTickCount() - started) * portTICK_PERIOD_MS, 40000);
    };
    float peakCurrentRise = 0;
    motor_feedback_logic::HatContactDetector hatContact;
    // A belt that skips before the current reaches the homing limit would
    // otherwise go on skipping for the whole pass (belt_scan_logic.h).
    const float slipLimit = !context.useHat ? motor::getHomingCurrentLimit()
        : context.serialMotion ? Config::Hat::sensorlessCurrentLimitAmps
                               : Config::Hat::homingCurrentAmps;
    belt_scan::HomingSlipWatch slipWatch(slipLimit);
    // Fast board trip (STEP/DIR): two readings in a row over the board's
    // homing limit, polled every millisecond.
    const bool fastBoard = !context.serialMotion;
    const float boardLimit = Config::Driver::sensorlessCurrentLimit;
    float previousBoardRise = 0;
    while (motorHomingTicketCurrent(context.ticket)) {
        bool overLimit;
        float slipReading = NAN;
        float boardRise = NAN;
        float boardPair = NAN;  // the lower of this reading and the last
        bool boardTrip = false;
        if (fastBoard) {
            boardRise = fastBoardPercent() - boardIdle;
            boardPair = std::min(boardRise, previousBoardRise);
            previousBoardRise = boardRise;
            boardTrip = boardPair > boardLimit && stepper->isRunning();
        }
        if (context.useHat) {
            if (timedOut()) {
                failHoming(context, ui::strings::homingTookTooLong);
                return;
            }
            OssmHatTelemetry sample;
            const HatCheck check = checkHatSample(sample);
            // Serial motion has no board trip to fall back on: it stops at
            // the first bad reading, as before.
            if (check == HatCheck::Failed || (check == HatCheck::Retry && context.serialMotion)) {
                failHatSample(context);
                return;
            }
            if (check == HatCheck::Retry) {
                // STEP/DIR: the board's fast trip still watches this poll.
                overLimit = boardTrip;
            } else {
                const float current = sample.currentAmps;
                slipReading = current;
                // On STEP/DIR the pulses already sent keep pressing the stop
                // until they are taken back. React to the first loaded sample
                // and retreat quickly, as boards without a HAT do, so the contact
                // ends well inside an external guard's 200 ms limit.
                overLimit = context.serialMotion
                    ? hatContact.update(sample.sequence, sample.updatedAtMs,
                          sample.positionCounts, current, Config::Hat::sensorlessCurrentLimitAmps,
                          32768.0 / (Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm))
                    : homing_logic::isCurrentOverLimit(current, 0, Config::Hat::homingCurrentAmps) || boardTrip;
            }
        } else {
            // Two fast readings in a row (the lower of them), not the 50 ms
            // average of motor::getCurrent().
            const float current = boardPair;
            const float limit = motor::getHomingCurrentLimit();
            slipReading = current;
            peakCurrentRise = std::max(peakCurrentRise, current);
            using homing_logic::SeekResult;
            const auto result = homing_logic::evaluateSensorlessSeek(
                timedOut(), stepper->isRunning(), current, limit);
            if (result == SeekResult::TravelEnded || result == SeekResult::TimedOut) {
                const char *message = result == SeekResult::TravelEnded
                    ? ui::strings::homingNoContact : ui::strings::homingTookTooLong;
                failHoming(context, message);
                ESP_LOGE("Homing", "Pass %u: %s Peak current %.2f%% above idle, limit %.2f%%.",
                         context.pass, message, peakCurrentRise, limit);
                return;
            }
            overLimit = result == SeekResult::Contact;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        bool slipped = false;
        if (!overLimit && std::isfinite(slipReading)) {
            const float mm = static_cast<float>(stepper->getCurrentPosition()) / Config::Driver::stepsPerMM;
            slipped = slipWatch.update(mm, slipReading);
            if (slipped) {
                beltSlipped.store(true);
                Serial.printf("HOMING_SLIP pass=%u why=%s contactMm=%.2f atMm=%.2f peak=%.3f limit=%.3f hat=%d\n",
                              context.pass, slipWatch.why(), slipWatch.contactMm(), mm, slipWatch.peak(),
                              slipLimit, context.useHat ? 1 : 0);
            }
        }
        if (!overLimit && !slipped) { vTaskDelay(1); continue; }
        const float contactCmdMm = static_cast<float>(stepper->getCurrentPosition()) / Config::Driver::stepsPerMM;
        int32_t retreat = 0;
        if (!runMotorHomingCommand(context.ticket, [&] {
            hardStopOnContact(context.serialMotion);
            stepper->setSpeedInHz(context.serialMotion ? 30_mm : 250_mm);
            retreat = stepper->getCurrentPosition() - sign * Config::Driver::homingOffsetMn;
            return true;
        })) return;
        {
            const uint32_t stoppingAt = millis();
            while (stepper->isRunning()) {
                if (!motorHomingTicketCurrent(context.ticket)) return;
                if (millis() - stoppingAt >= 1000) break;
                vTaskDelay(pdMS_TO_TICKS(5));
            }
        }
        const int32_t firstStop = stepper->getCurrentPosition();
        // Printed after the stop so the serial write cannot delay it.
        Serial.printf("HOMING_CONTACT pass=%u board=%d boardRise=%.2f cmdMm=%.2f stopMm=%.2f slip=%d\n", context.pass,
                      boardTrip ? 1 : 0, boardRise, contactCmdMm,
                      static_cast<float>(firstStop) / Config::Driver::stepsPerMM, slipped ? 1 : 0);
        if (slipped) {
            // A slipping belt homes on the furthest the command went once it
            // has come to a stop (Alex, 2026-12-13).
            const int32_t furthest = firstStop;
            retreat = furthest - sign * Config::Driver::homingOffsetMn;
            Serial.printf("HOMING_SLIP home pass=%u furthestMm=%.2f\n", context.pass,
                          static_cast<float>(furthest) / Config::Driver::stepsPerMM);
        }
        // The first contact comes at 30 mm/s (25 mm/s before 2026-12-15) and the trip is seen a reading
        // late: the command runs 1.0 to 1.4 mm into the stop at 4.9 to 9.5 A
        // (bench, 2026-12-13), above what a loose belt holds (3.4 to 5 A).
        // A belt that skipped there still tripped the limit, so touch the
        // stop again slowly: a skip moved it by a tooth.
        if (!slipped && !context.serialMotion && !getMotorSafetyStatus().required) {
            int32_t second = 0;
            const RetouchResult touch = retouchSlowly(context, sign, second);
            if (touch == RetouchResult::Aborted) return;
            if (touch == RetouchResult::Touched) {
                const float firstMm = static_cast<float>(firstStop) / Config::Driver::stepsPerMM;
                const float secondMm = static_cast<float>(second) / Config::Driver::stepsPerMM;
                const float shiftMm = sign * (secondMm - firstMm);
                const bool skipped = belt_scan::retouchShowsSkip(shiftMm);
                Serial.printf("HOMING_RETOUCH pass=%u firstMm=%.2f secondMm=%.2f shiftMm=%.2f skip=%d\n",
                              context.pass, firstMm, secondMm, shiftMm, skipped ? 1 : 0);
                if (skipped) {
                    slipped = true;
                    beltSlipped.store(true);
                    // Home on the furthest the slow touch went once stopped.
                    retreat = second - sign * Config::Driver::homingOffsetMn;
                    Serial.printf("HOMING_SLIP pass=%u why=retouch shiftMm=%.2f\n", context.pass, shiftMm);
                    Serial.printf("HOMING_SLIP home pass=%u furthestMm=%.2f\n", context.pass, secondMm);
                }
            } else {
                Serial.printf("HOMING_RETOUCH pass=%u no contact on the slow touch; first contact kept\n",
                              context.pass);
            }
            if (!runMotorHomingCommand(context.ticket, [] {
                stepper->setSpeedInHz(250_mm);
                return true;
            })) return;
        }
        if (!moveAndWait(context, retreat, true)) {
            failHoming(context, motorSafetyReason(), context.useHat);
            return;
        }
        // The serial axis reads telemetry and takes its own short lock. Keep
        // that work outside the guard's publication critical section.
        const int32_t stoppedPosition = stepper->getCurrentPosition();
        if (!commitMotorHomingState(context.ticket, [&] {
            calibration.measuredStrokeSteps = homing_logic::calculateMeasuredStroke(
                stoppedPosition, Config::Driver::maxStrokeSteps);
            return true;
        })) return;
        if (context.useHat) finishMotorFeedbackHomingPass(context.ticket);
        if (!motorSafetyEndHomingPass(context.ticket)) {
            failHoming(context, motorSafetyReason(), context.useHat);
            return;
        }
        if (!runMotorHomingCommand(context.ticket, [] {
            stepper->forceStopAndNewPosition(0);
            stepperFrame = StepperFrame::Native;
            return true;
        })) return;
        if (context.useHat && !rebaseMotorFeedbackAtHome(context.ticket) && backward) {
            failHoming(context, "OSSM HAT position reference failed. Re-home before use.", true);
            return;
        }
        if (!motorHomingTicketCurrent(context.ticket)) return;
        if (backward && !motorSafetyBeginNormalOperation(context.ticket)) {
            failHoming(context, motorSafetyReason(), context.useHat);
            return;
        }
        const int32_t rest = homing_logic::calculatePostHomingPosition(
            sign, calibration.measuredStrokeSteps, parkExtensionMm, Config::Driver::stepsPerMM);
        // After the first stop every STEP/DIR board returns fast to where
        // the pass started before the second pass seeks (Alex, 2026-12-15);
        // only serial motion leaves that to the second pass.
        if ((!context.serialMotion || backward) && !moveAndWait(context, rest)) {
            failHoming(context, motorSafetyReason(), context.useHat);
            return;
        }
        if (!commitMotorHomingState(context.ticket, [] { setHomingActive(false, false); return true; })) return;
        if (backward) feedbackTimingMilestone(feedback_timing::Milestone::HomingDone);
        stateMachine->process_event(HomingPassDone{context.ticket, context.pass});
        return;
    }
}

void startHomingTask(void *parameter) {
    const HomingTaskContext context = *static_cast<HomingTaskContext *>(parameter);
    delete static_cast<HomingTaskContext *>(parameter);
    runHomingPass(context);
    resumeMqttAfterHoming();
    vTaskDelete(nullptr);
}

void createHomingTask(MotorHomingTicket ticket, uint8_t pass) {
    if (!motorHomingTicketCurrent(ticket)) return;
    auto *context = new (std::nothrow) HomingTaskContext{ticket, pass, ossmHatDetected(),
                                                           motorMotionUsesSerial()};
    BaseType_t created = pdFAIL;
    for (int attempt = 0; context != nullptr && attempt < 20 && created != pdPASS; ++attempt) {
        if (attempt > 0) vTaskDelay(pdMS_TO_TICKS(250));
        if (!motorHomingTicketCurrent(ticket)) break;
        // 4,096 B: a homing pass used at most 1,260 of 7,680 B with and without
        // an OSSM HAT (Test Rig, 2026-12-12). The rule (peak + 1 KB) gives 2,560;
        // the rest is for a failed pass, which was not measured.
        created = xTaskCreatePinnedToCore(startHomingTask, "startHomingTask",
            4096, context, configMAX_PRIORITIES - 1,
            &Tasks::runHomingTaskH, Tasks::operationTaskCore);
    }
    if (created == pdPASS) return;
    delete context;
    if (commitMotorHomingState(ticket, [] { taskCreationFailed.store(true); return true; })) {
        errorState.message = ui::strings::homingTookTooLong;
        errorState.rs485 = false;
        const HomingTaskContext failed{ticket, pass, ossmHatDetected(), motorMotionUsesSerial()};
        failHoming(failed, ui::strings::homingTookTooLong);
    }
}

}  // namespace

void startHoming() {
    // First instruction reserves this request. No asynchronous work may adopt
    // a later ticket after a stop, even if task creation or setup takes seconds.
    const auto ticket = beginMotorHomingSession();
    taskCreationFailed.store(false);
    beltSlipped.store(false);
    if (mqttMutex == nullptr) mqttMutex = xSemaphoreCreateMutex();
    createHomingTask(ticket, 1);
}

void startSecondHoming(homing_session::Ticket ticket) {
    // SML executes this while the source state is still forward. Pass number
    // and authorization come from the completed request, never current UI.
    createHomingTask(ticket, 2);
}

bool hasTaskCreationFailed() { return taskCreationFailed.load(); }

bool beltSlipSeen() { return beltSlipped.load(); }

void clearBeltSlip() { beltSlipped.store(false); }

bool dropHomeIfReferenceLost(bool patternRunning) {
    if (!calibration.isHomed) return false;
    if (!home_reference::dropsHome(true, motorHomeReferenceLost(), patternRunning)) return false;
    calibration.isHomed = false;
    ESP_LOGW("Homing", "The motor stopped answering after the last home, so its position "
             "reference is gone. The next mode homes first.");
    return true;
}

bool isStrokeTooShort() {
    if (calibration.measuredStrokeSteps > Config::Driver::minStrokeLengthMm) {
        return false;
    }
    errorState.message = ui::strings::strokeTooShort;
    errorState.rs485 = false;
    return true;
}

}  // namespace homing
