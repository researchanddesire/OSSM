#include "homing.h"

#include "Strings.h"
#include "belt_scan_logic.h"
#include "home_reference_logic.h"
#include "homing_contact_logic.h"
#include "homing_logic.h"
#include "motor_safety_text.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "constants/UserConfig.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/state.h"
#include "services/boardSupply.h"
#include "services/driveTuning.h"
#include "services/forceLimit.h"
#include "services/communication/mqtt.h"
#include "services/led.h"
#include "services/motor.h"
#include "services/stepper.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
#include "services/feedbackTiming.h"
#include "services/motorSafety.h"
#include "services/restartRest.h"
#include "services/benchRestart.h"  // BENCH ONLY
#include "services/tasks.h"
#include "utils/analog.h"

#include <esp_heap_caps.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <new>

namespace sml = boost::sml;
using namespace sml;

namespace homing {

namespace {

using homing_contact::Verdict;

// Steps per second.
constexpr uint32_t seekHz = 25_mm;
// The second touch of a stop.
constexpr uint32_t slowTouchHz = 5_mm;
// Off a stop, and back to where the pass started.
constexpr uint32_t returnHz = 250_mm;
// The way back of a pass that found no stop.
constexpr uint32_t slowReturnHz = 100_mm;
// The second touch starts this far off the stop and ends, if nothing is
// there, this far past the first.
constexpr int32_t backOffSteps = 3_mm;
constexpr int32_t slowTouchPastSteps = 6_mm;
// The second look at a weak push (homing_contact::WeakPush) starts this far
// before it. A servo that winds up slowly shows a stop some millimetres late,
// and the carriage has to stand free first.
constexpr int32_t weakBackOffSteps = 10_mm;
// Two touches that lie further apart did not meet the same stop.
constexpr float sameStopMm = 2.0f;
// The whole pass, from the first step of its seek. The look at a weak push gets as
// long again.
constexpr uint32_t passLimitMs = 40000;
// The second touch of a stop that is in doubt (touchAgainForSure). It may press on
// that stop, or on somebody, for all of this time, so it gets less.
constexpr uint32_t sureTouchLimitMs = 20000;
// A pass used at most 1,260 of 7,680 B with and without an OSSM HAT (Test Rig,
// 2026-12-12), before it printed what its sensors showed. "Pass n done: stack
// left" in the log says what this one leaves. A failed pass was not measured.
constexpr uint32_t taskStackBytes = 4096;

// Set when a pass stopped on a skipping belt; read when homing ends.
std::atomic_bool beltSlipped{false};

// Set when a stop was found by its weak push. Until the next restart a seek
// then ends at such a push, instead of pressing on for the rest of its way.
std::atomic_bool weakStops{false};

struct HomingTaskContext {
    MotorHomingTicket ticket;
    uint8_t pass;
    bool useHat;
};

// One pass while it runs. It lives on its own task's stack, so a pass whose
// request was replaced cannot touch the next one's.
struct Pass : HomingTaskContext {
    explicit Pass(const HomingTaskContext &context) : HomingTaskContext(context) {}
    homing_contact::ReadingWatch readings;  // the servo's, through the HAT
    homing_contact::LevelAtRest boardAtRest;  // see boardPercent()
    homing_contact::WeakPush weakPush;        // of this pass's seeks, without a HAT
    uint32_t seekingSinceMs = 0;
    uint32_t seekLimitMs = passLimitMs;
    int32_t startedAt = 0;  // where its way back ends: the carriage is free here

    void startClock(uint32_t limitMs = passLimitMs) {
        seekingSinceMs = millis();
        seekLimitMs = limitMs;
    }
};

// Where an approach to a stop began, until the carriage has left that stop
// again. If a new home finds one, the last home was stopped in between.
constexpr int32_t noApproach = INT32_MIN;
std::atomic<int32_t> openApproach{noApproach};
// Where a push below the limit began on it (homing_contact::WeakPush). The
// command may have gone on a long way behind the stop since.
std::atomic<int32_t> openPush{noApproach};

bool mqttPausedForHoming = false;
SemaphoreHandle_t mqttMutex = nullptr;
std::atomic_bool taskCreationFailed{false};

float inMm(int32_t steps) { return static_cast<float>(steps) / Config::Driver::stepsPerMM; }
int32_t inSteps(float mm) { return lroundf(mm * Config::Driver::stepsPerMM); }

// `motorSilent`: the servo stopped answering, so the Error page may offer to
// go on without its readings (pages::withoutHatOffered).
void failHoming(const HomingTaskContext &context, const char *message, bool motorSilent = false) {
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
    stateMachine->process_event(HomingFailed{context.ticket, message, motorSilent});
}

void failHoming(const HomingTaskContext &context, motor_safety_text::Homing reason) {
    failHoming(context, motor_safety_text::forHoming(reason));
}

// The motor guard refused or stopped a step. The Error page gets the customer
// text (motor_safety_text.h); the log keeps the guard's own reason.
void failHomingForSafety(const HomingTaskContext &context) {
    const MotorSafetyTexts texts = motorSafetyTexts();
    ESP_LOGE("Homing", "Pass %u stopped by the motor guard: %s", context.pass, texts.reason);
    failHoming(context, texts.customer, texts.motorSilent);
}

// The servo's readings stopped, or none came when one was needed.
void failWithoutReadings(const HomingTaskContext &context, const char *when) {
    ESP_LOGE("Homing", "Pass %u: no reading from the servo %s. The board reads a motor supply of %.1f V.",
             context.pass, when, boardSupply::volts());
    failHoming(context, motor_safety_text::forFault(step_dir_interlock::Fault::TelemetryStale), true);
}

// The servo's newest reading through the HAT. `sample` holds it when the
// answer is Good.
Verdict lookAtServo(Pass &pass, OssmHatTelemetry &sample) {
    homing_contact::Look seen;
    seen.available = readOssmHatTelemetry(sample);
    const uint32_t now = millis();
    if (seen.available) {
        seen.ageMs = now - sample.updatedAtMs;
        seen.sequence = sample.sequence;
        seen.alarm = sample.alarm;
    }
    return pass.readings.look(seen, now);
}

// False when the servo's readings have ended the pass. The Error page then
// has the reason.
bool readingsAllow(const Pass &pass, Verdict verdict) {
    if (verdict == Verdict::Lost) {
        failWithoutReadings(pass, "for 300 ms");
        return false;
    }
    if (verdict == Verdict::Alarm) {
        ESP_LOGE("Homing", "Pass %u: the servo reports alarm 0x%02X.", pass.pass, pass.readings.alarm());
        char text[motor_safety_text::alarmTextSize];
        motor_safety_text::forAlarm(pass.readings.alarm(), text, sizeof(text));
        failHoming(pass, text);
        return false;
    }
    return true;
}

// At rest: waits for a reading without an alarm. False when the pass is over.
bool waitForReading(Pass &pass, OssmHatTelemetry &sample) {
    while (motorHomingTicketCurrent(pass.ticket)) {
        const Verdict verdict = lookAtServo(pass, sample);
        if (!readingsAllow(pass, verdict)) return false;
        if (verdict == Verdict::Good && !homing_contact::alarmStopsMotor(sample.alarm)) return true;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

// At rest, with the carriage free: the supply has to be good enough for the
// motor (homing_contact::RestingSupply). It is not looked at again while the
// pass moves. False when the pass is over.
bool supplyAllows(Pass &pass) {
    homing_contact::RestingSupply supply;
    OssmHatTelemetry sample;
    while (waitForReading(pass, sample)) {
        const auto found = supply.look(sample.voltageVolts, millis());
        if (found == homing_contact::Supply::Good) return true;
        if (found == homing_contact::Supply::TooWeak) {
            ESP_LOGE("Homing", "Pass %u: the servo reads a supply of %.1f V at rest and needs %.0f V.",
                     pass.pass, sample.voltageVolts, motor_supply::minimumVolts);
            failHoming(pass, motor_safety_text::Homing::SupplyTooWeak);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

bool submitMove(const HomingTaskContext &context, int32_t target) {
    return runMotorHomingCommand(context.ticket, [&] {
        return motorSafetyCanEnableOutputs() && stepper->moveTo(target, false) == 0;
    });
}

// False when the pass is over. The Error page then has the reason, unless the
// request was replaced or stopped.
bool moveAndWait(Pass &pass, int32_t target) {
    if (!submitMove(pass, target)) {
        if (motorHomingTicketCurrent(pass.ticket)) failHomingForSafety(pass);
        return false;
    }
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(pass.ticket)) return false;
        if (pass.useHat) {
            OssmHatTelemetry sample;
            if (!readingsAllow(pass, lookAtServo(pass, sample))) return false;
            if (!motorSafetyCanEnableOutputs()) {
                failHomingForSafety(pass);
                return false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return motorHomingTicketCurrent(pass.ticket);
}

// A reading taken at rest at least 150 ms after `since`, the moment the last
// move ended. False when the pass is over.
bool waitForSettledReading(Pass &pass, uint32_t since, OssmHatTelemetry &sample) {
    constexpr uint32_t settleMs = 150;
    while (waitForReading(pass, sample)) {
        const uint32_t after = sample.updatedAtMs - since;
        if (after >= settleMs && after < 0x80000000U) return true;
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

// The board's own current sensor, as percent of the 12-bit range like
// motor::getCurrent(). That one averages 50 conversions a millisecond apart, and
// at 25 mm/s the command ran 1.0 to 1.4 mm into a stop before a pass saw it
// (bench, 2026-12-13). This is two conversions, taken every millisecond. More of
// them would hold up a stop command: this task runs above Bluetooth and Wi-Fi on
// the same core.
float boardPercent() {
    constexpr int reads = 2;
    uint32_t sum = 0;
    for (int i = 0; i < reads; ++i) sum += analogRead(Pins::Driver::currentSensorPin);
    return 100.0f * static_cast<float>(sum) / static_cast<float>(reads) / 4096.0f;
}

// Its level with the motor at rest: the mean of 32 such readings.
float boardPercentAtRest() {
    constexpr int readings = 32;
    float sum = 0;
    for (int i = 0; i < readings; ++i) {
        sum += boardPercent();
        vTaskDelay(1);
    }
    return sum / static_cast<float>(readings);
}

float boardPercentOverOneSecond() {
    return getAnalogAveragePercent(SampleOnPin{Pins::Driver::currentSensorPin, 1000});
}

// A servo left pressing on a stop (it keeps its STEP target through a
// processor restart) would be read as an end stop on the pass's first sample.
// Take its target back to where the carriage stands, by the drive's own
// following error (homing_logic::RestUnload). A carriage that reads free at
// rest costs nothing here. Returns false when the pass is over.
bool unloadRestingPress(Pass &pass) {
    OssmHatTelemetry sample;
    if (!waitForReading(pass, sample)) return false;
    homing_logic::RestUnload unload(Config::Hat::homingCurrentAmps);
    if (!unload.loaded(sample.currentAmps)) return motorHomingTicketCurrent(pass.ticket);
    using Action = homing_logic::RestUnload::Action;
    const float restAmps = sample.currentAmps;
    float restErrorMm = NAN;
    const int32_t origin = stepper->getCurrentPosition();
    // The first look may be any full read from now on: nothing has moved.
    uint32_t since = millis() - 150;
    for (;;) {
        float errorMm = 0;
        if (unload.needsError()) {
            if (!settledFollowingError(pass, since, errorMm)) {
                if (motorHomingTicketCurrent(pass.ticket)) failWithoutReadings(pass, "of its following error");
                return false;
            }
            if (std::isnan(restErrorMm)) restErrorMm = errorMm;
        }
        const auto step = unload.next(sample.currentAmps, errorMm);
        if (step.action == Action::Proceed) {
            if (unload.wasPressed()) {
                ESP_LOGW("Homing", "Pass %u: motor was pressing at rest (%.2f A, its target %.2f mm "
                         "past the carriage); now %.2f A with the target moved %.2f mm.",
                         pass.pass, restAmps, restErrorMm, sample.currentAmps, step.offsetMm);
                // That press was in the board's reading at rest as well.
                pass.boardAtRest = homing_contact::LevelAtRest(boardPercentAtRest());
            }
            return motorHomingTicketCurrent(pass.ticket);
        }
        if (step.action == Action::Fail) {
            ESP_LOGE("Homing", "Pass %u: motor still pressing at rest (%.2f A and %.2f mm at first, "
                     "%.2f A and %.2f mm now, target moved %.2f mm).", pass.pass, restAmps,
                     restErrorMm, sample.currentAmps, errorMm, step.offsetMm);
            failHoming(pass, motor_safety_text::Homing::Pressing);
            return false;
        }
        // Native pulses count the encoder up (Config::Hat::countsPerPulse),
        // so the offset is in native steps as it stands; RestUnload turns it
        // round on a machine that shows otherwise.
        const int32_t target = origin +
            static_cast<int32_t>(lroundf(step.offsetMm * Config::Driver::stepsPerMM));
        if (!moveAndWait(pass, target)) return false;
        since = millis();
        if (!waitForSettledReading(pass, since, sample)) return false;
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

bool prepareHoming(Pass &pass) {
    // The pulses of the run before this one may still be ending. The frame and
    // the direction change only while nothing moves.
    const uint32_t waitingAt = millis();
    while (stepper->isRunning()) {
        if (!motorHomingTicketCurrent(pass.ticket) || millis() - waitingAt >= 200)
            return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!runMotorHomingCommand(pass.ticket, [&] {
        if (!stepper->isRunning()) stepperTranslateFrame(StepperFrame::Native);
        stepper->setAcceleration(1000_mm);
        stepper->setSpeedInHz(seekHz);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        return true;
    })) return false;
    // Without a HAT this level is also what play modes measure from.
    pass.boardAtRest = homing_contact::LevelAtRest(
        pass.useHat ? boardPercentAtRest() : boardPercentOverOneSecond());
    return commitMotorHomingState(pass.ticket, [&] {
        setHomingActive(true, false);
        calibration.isHomed = false;
        calibration.isForward = true;  // preserve the legacy next-stroke direction
        calibration.measuredStrokeSteps = 0;
        if (!pass.useHat) calibration.currentSensorOffset = pass.boardAtRest.level();
        return true;
    });
}

// Moves off a stop, or back from where one should have been.
bool leaveStop(Pass &pass, int32_t target) {
    if (!moveAndWait(pass, target)) return false;
    openApproach = openPush = noApproach;
    return true;
}

// One look at how hard the carriage pushes.
struct Load {
    // The board's sensor: percent above its level at rest (PushOnBoard).
    float board = NAN;
    // The servo's own reading: NAN without one, or while none is fresh.
    float amps = NAN;
    // What the board's sensor has to show for a stop.
    float boardLimit = Config::Driver::sensorlessCurrentLimit;

    bool onBoard() const { return homing_logic::isCurrentOverLimit(board, 0, boardLimit); }
    bool onServo() const {
        return homing_logic::isCurrentOverLimit(amps, 0, Config::Hat::homingCurrentAmps);
    }
};

// The first of the two sensors to show a push ends the seek. The servo's
// readings are some 20 to 50 ms apart; the board's sensor is read each time.
// False when the pass is over.
bool lookAtLoad(Pass &pass, homing_contact::PushOnBoard &onBoard, Load &load) {
    if (!pass.useHat && motor::hasHat()) {
        // An OSSM ALT whose servo answers: its own reader has the current, in
        // amps. Where the servo stops answering, the board's sensor takes over.
        load.amps = motor::getCurrent();
        return true;
    }
    const float percent = boardPercent();
    // The motor pressed on a stop when the pass began and gets free only now.
    // Nothing may go back there.
    if (!pass.useHat && pass.boardAtRest.update(percent))
        openApproach = pass.startedAt = stepper->getCurrentPosition();
    load.board = onBoard.update(percent - pass.boardAtRest.level());
    if (!pass.useHat) return true;
    OssmHatTelemetry sample;
    const Verdict verdict = lookAtServo(pass, sample);
    // While one is missing the board's sensor looks alone.
    if (verdict == Verdict::Good) load.amps = sample.currentAmps;
    return readingsAllow(pass, verdict);
}

enum class SeekEnd : uint8_t {
    Stop,     // the carriage pushes on it
    Slip,     // the belt skips on it before the load gets that far
    Weak,     // a push below the limit went on (only once weakStops is set)
    Nothing,  // the whole way and no stop
    TooLong,  // no stop in the time that a pass has
    Over,     // the pass has failed (reported) or is no longer wanted
};

// One approach to a stop, and what the sensors showed.
struct Approach {
    SeekEnd end = SeekEnd::Over;
    int32_t seenAt = 0;     // where the command stood when it was seen
    int32_t stoppedAt = 0;  // and once it had stopped
    Load load;              // when it was seen; the highest where none was
    float freeBoard = NAN;  // the highest while the carriage ran free
    float freeAmps = NAN;
    float slipFromMm = NAN;
    float slipPeak = NAN;
};

// The step count starts at zero where the carriage stands now.
bool countFromHere(const HomingTaskContext &context) {
    return runMotorHomingCommand(context.ticket, [] {
        stepper->forceStopAndNewPosition(0);
        stepperFrame = StepperFrame::Native;
        return true;
    });
}

// Stops the command where it stands. stopMove() would ramp down behind the
// pulses already queued: the command went on for 35 to 60 ms, 0.85 to 1.55 mm
// further into the stop (bench, 2026-12-13). The next move is a fast one.
bool stopOnContact(const Pass &pass, int32_t &stoppedAt) {
    if (!runMotorHomingCommand(pass.ticket, [] {
        stepper->forceStopAndNewPosition(stepper->getCurrentPosition());
        stepper->setSpeedInHz(returnHz);
        return true;
    })) return false;
    const uint32_t since = millis();
    while (stepper->isRunning() && static_cast<uint32_t>(millis() - since) < 1000) {
        if (!motorHomingTicketCurrent(pass.ticket)) return false;
        vTaskDelay(1);
    }
    stoppedAt = stepper->getCurrentPosition();
    return motorHomingTicketCurrent(pass.ticket);
}

// Runs the carriage towards `target` until it meets a stop, and stops there,
// still pushing: the pulses already sent press on until they are taken back.
// So nothing is printed here; the caller moves away first.
Approach approachStop(Pass &pass, int32_t target, uint32_t speedHz,
                      float boardLimit = Config::Driver::sensorlessCurrentLimit) {
    Approach seen;
    if (!runMotorHomingCommand(pass.ticket, [speedHz] {
        stepper->setSpeedInHz(speedHz);
        return true;
    })) return seen;
    if (openApproach == noApproach) openApproach = stepper->getCurrentPosition();
    if (!submitMove(pass, target)) {
        if (motorHomingTicketCurrent(pass.ticket)) failHomingForSafety(pass);
        return seen;
    }
    // The slip watch follows one sensor, the servo's where there is one.
    const bool servo = pass.useHat || motor::hasHat();
    belt_scan::HomingSlipWatch slip(servo ? Config::Hat::homingCurrentAmps
                                          : Config::Driver::sensorlessCurrentLimit);
    homing_contact::FreeTravelPeak freeBoard, freeAmps;
    homing_contact::PushOnBoard onBoard;
    while (motorHomingTicketCurrent(pass.ticket)) {
        Load load;
        load.boardLimit = boardLimit;
        if (!lookAtLoad(pass, onBoard, load)) return seen;
        const int32_t at = stepper->getCurrentPosition();
        if (!pass.useHat) {
            pass.weakPush.update(inMm(at), load.board);
            openPush = pass.weakPush.pushing() ? inSteps(pass.weakPush.fromMm()) : noApproach;
        }
        freeBoard.update(inMm(at), load.board);
        freeAmps.update(inMm(at), load.amps);
        using homing_logic::SeekResult;
        const auto result = homing_logic::evaluateSeek(
            homing_logic::isHomingTimedOut(millis() - pass.seekingSinceMs, pass.seekLimitMs),
            stepper->isRunning(), load.onBoard() || load.onServo());
        const bool slipped = result == SeekResult::Seeking &&
                             slip.update(inMm(at), servo ? load.amps : load.board);
        const bool weak = result == SeekResult::Seeking && weakStops && pass.weakPush.seen();
        if (result == SeekResult::Seeking && !slipped && !weak) {
            vTaskDelay(1);
            continue;
        }
        seen.seenAt = seen.stoppedAt = at;
        seen.load = load;
        if (result == SeekResult::TimedOut || result == SeekResult::TravelEnded) {
            seen.load.board = freeBoard.highest();
            seen.load.amps = freeAmps.highest();
            seen.end = result == SeekResult::TimedOut ? SeekEnd::TooLong : SeekEnd::Nothing;
            return seen;
        }
        if (!stopOnContact(pass, seen.stoppedAt)) return seen;
        seen.freeBoard = freeBoard.value();
        seen.freeAmps = freeAmps.value();
        if (slipped) {
            seen.slipFromMm = slip.contactMm();
            seen.slipPeak = slip.peak();
        }
        seen.end = slipped ? SeekEnd::Slip : weak ? SeekEnd::Weak : SeekEnd::Stop;
        return seen;
    }
    return seen;
}

// What a pass found at its stop.
struct StopFound {
    // Where the command stood on the stop. The home is measured from here.
    int32_t at = 0;
    homing_contact::Touches touches{};
    Approach last;       // the touch the carriage still pushes with
    uint8_t touch = 1;   // which one that is
    float shiftMm = NAN; // how far past the first the second one was
    bool skipped = false;
};

// If the last home was stopped on its way to a stop, maybe just as the carriage
// touched it, a 57AIM30 has pressed on it ever since. Nothing shows that on a
// board without a HAT, and a first pass that goes the same way would only press
// harder. So go back a little first, the way the carriage came.
bool leaveLastStop(Pass &pass) {
    const int32_t cameFrom = openApproach;
    if (cameFrom == noApproach) return true;
    const int32_t pushedFrom = openPush;
    const int32_t here = stepper->getCurrentPosition();
    int32_t farthest = Config::Driver::homingOffsetMn;
    if (pushedFrom != noApproach) farthest += std::abs(here - pushedFrom);
    pass.startClock();
    const Approach back =
        approachStop(pass, here + std::clamp(cameFrom - here, -farthest, farthest), seekHz);
    // Its readings start from a motor that presses, so they don't show that
    // push. A home that is stopped on this way leaves the next one the rest.
    openPush = pushedFrom;
    if (back.end == SeekEnd::Over) return false;
    // There is a stop on this side: somebody has moved the rod since.
    const bool met = back.end != SeekEnd::Nothing || pass.weakPush.seen();
    if (met && !moveAndWait(pass, here)) return false;
    openApproach = openPush = noApproach;
    const float before = pass.boardAtRest.level();
    pass.boardAtRest = homing_contact::LevelAtRest(boardPercentOverOneSecond());
    ESP_LOGW("Homing", "The last home was stopped on its way to a stop, so this one went back %.2f mm "
             "first. Board at rest: %.2f %%, before that %.2f %%.",
             std::fabs(inMm(stepper->getCurrentPosition() - here)), pass.boardAtRest.level(), before);
    return motorHomingTicketCurrent(pass.ticket);
}

// How a pass has to treat its stops now. Asked at the stop: a HAT that hears
// another master on its bus stays receive-only from then on.
homing_contact::Touches touchesNow() {
    return homing_contact::touches(getMotorSafetyStatus().receiveOnly, ossmHatOff(),
                                   ossmHatOffForThisBootOnly());
}

void logApproach(const Pass &pass, uint8_t touch, const homing_contact::Touches &touches,
                 const Approach &seen) {
    Serial.printf("HOMING_CONTACT pass=%u touch=%u/%u why=%s by=%s cmdMm=%.2f stopMm=%.2f board=%.2f "
                  "amps=%.2f freeBoard=%.2f freeAmps=%.2f restBoard=%.2f\n", pass.pass, touch, touches.perStop, touches.why,
                  seen.end == SeekEnd::Slip ? "slip" : seen.load.onBoard() ? "board" : "servo",
                  inMm(seen.seenAt), inMm(seen.stoppedAt), seen.load.board, seen.load.amps,
                  seen.freeBoard, seen.freeAmps, pass.boardAtRest.level());
    if (seen.end == SeekEnd::Slip)
        Serial.printf("HOMING_SLIP pass=%u why=drops fromMm=%.2f peak=%.2f\n", pass.pass, seen.slipFromMm,
                      seen.slipPeak);
}

// Ends a pass that ran out of way or time. The carriage may be pressing on a
// stop that no sensor showed, with the servo's target as much as the whole way
// behind it. A 57AIM30 doesn't see the enable line, so it would go on pressing
// on the Error page and after a restart. Take its target back to where the
// pass began before the page comes up. Slowly: nothing has shown where the
// stops are. A stop, lost readings or an alarm end this way too.
void failWithoutStop(Pass &pass, const Approach &last) {
    const bool tooLong = last.end == SeekEnd::TooLong;
    ESP_LOGE("Homing", "Pass %u: no stop found %s. Highest load: board %.2f %% above rest (limit %.2f), "
             "servo %.2f A (limit %.2f).", pass.pass, tooLong ? "in time" : "on the whole way",
             last.load.board, Config::Driver::sensorlessCurrentLimit, last.load.amps,
             Config::Hat::homingCurrentAmps);
    if (!runMotorHomingCommand(pass.ticket, [] {
        stepper->setSpeedInHz(slowReturnHz);
        return true;
    })) return;
    if (!leaveStop(pass, pass.startedAt)) return;
    failHoming(pass, tooLong ? ui::strings::homingTookTooLong
                             : motor_safety_text::forHoming(motor_safety_text::Homing::NoStopFound));
}

// Where the carriage was still free, a little in front of the push that the pass
// felt. Not past the pass's start: nothing has shown the way there to be free.
int32_t inFrontOfPush(const Pass &pass, int16_t sign) {
    const int32_t before = inSteps(pass.weakPush.fromMm()) - sign * weakBackOffSteps;
    return sign < 0 ? std::min(before, pass.startedAt) : std::max(before, pass.startedAt);
}

// A seek has met no stop, but it felt a weak push. Goes back to where that
// began and looks for a stop there, slowly and with a lower limit. On true the
// carriage pushes on it. False when the pass is over.
//
// The seek went the whole way first, so a machine whose stops show by the
// normal limit never gets here (until weakStops is set, on one that has none).
// The stop is only looked for around the push and only by a carriage that stood
// free before: found later, with the command far behind the stop, it would make
// the stroke longer than the rail.
bool lookAtWeakPush(Pass &pass, int16_t sign, StopFound &found) {
    const Approach whole = found.last;
    const homing_contact::WeakPush push = pass.weakPush;
    const int32_t from = inSteps(push.fromMm());
    if (!runMotorHomingCommand(pass.ticket, [] {
        stepper->setSpeedInHz(slowReturnHz);
        return true;
    })) return false;
    if (!leaveStop(pass, inFrontOfPush(pass, sign))) return false;
    vTaskDelay(pdMS_TO_TICKS(150));
    const float rest = boardPercentOverOneSecond();
    if (!motorHomingTicketCurrent(pass.ticket)) return false;
    ESP_LOGW("Homing", "Pass %u: a weak push from %.2f mm on, up to %.2f %% above rest (a stop has %.2f). "
             "Looking there again, for %.2f. Board at rest: %.2f %%, before that %.2f %%.",
             pass.pass, push.fromMm(), push.highest(), Config::Driver::sensorlessCurrentLimit,
             homing_contact::weakStopPercent, rest, pass.boardAtRest.level());
    if (homing_contact::WeakPush::freeAgain(rest - pass.boardAtRest.level())) {
        pass.boardAtRest = homing_contact::LevelAtRest(rest);
        pass.weakPush = {};
        pass.startClock();
        found = StopFound{};
        found.last = approachStop(pass, from + sign * slowTouchPastSteps, slowTouchHz,
                                  homing_contact::weakStopPercent);
        if (found.last.end == SeekEnd::Over) return false;
        if (found.last.end == SeekEnd::Stop) {
            weakStops = true;
            found.at = found.last.stoppedAt;
            found.touches = {2, "weak"};
            found.touch = 2;
            found.shiftMm = sign * inMm(found.at - from);
            return true;
        }
    }
    failWithoutStop(pass, whole);
    return false;
}

// Whether the carriage, at rest 3 mm in front of the stop that it found, still
// pushes. Without a HAT there is only the board's sensor to tell.
bool stillPushes(const Pass &pass, const StopFound &found) {
    if (pass.useHat || !std::isfinite(found.last.load.board)) return false;
    // A servo that lets go time and again looks like a belt that skips.
    const float percent = (found.skipped ? boardPercentOverOneSecond() : boardPercentAtRest()) -
                          pass.boardAtRest.level();
    Serial.printf("HOMING_REST pass=%u aboveRest=%.2f freeBelow=%.2f\n", pass.pass, percent,
                  homing_contact::WeakPush::freePercent);
    return !homing_contact::WeakPush::freeAgain(percent);
}

// The carriage still pushes in front of the stop that it found. Either the servo
// holds it in a stiff place, or that stop raises the board's reading by hardly
// more than the limit, or by more the longer the carriage presses. Then it counted
// late, with the command far behind it, and a home from there would make the
// stroke longer than the rail.
//
// So the carriage goes back in front of the push, to where it stood free, and comes
// again at half the speed. A stop then shows the limit where it was found, and a
// higher one as well. A reading that comes late comes somewhere else, or not at
// all (in time), and the stop is where the push began.
bool touchAgainForSure(Pass &pass, int16_t sign, StopFound &found) {
    ESP_LOGW("Homing", "Pass %u: a stop at %.2f mm, but the carriage still pushes in front of it. "
             "The push began at %.2f mm.", pass.pass, inMm(found.at), pass.weakPush.fromMm());
    if (!moveAndWait(pass, inFrontOfPush(pass, sign))) return false;
    pass.startClock(sureTouchLimitMs);
    Approach again;
    float shiftMm = 0;
    for (const float limit : {Config::Driver::sensorlessCurrentLimit, homing_contact::clearStopPercent}) {
        again = approachStop(pass, found.at + sign * slowTouchPastSteps, seekHz / 2, limit);
        if (again.end == SeekEnd::Over) return false;
        shiftMm = sign * inMm(again.stoppedAt - found.at);
        if (again.end != SeekEnd::Stop || std::fabs(shiftMm) > sameStopMm)
            return lookAtWeakPush(pass, sign, found);
    }
    found.at = again.stoppedAt;
    found.last = again;
    found.touch = 2;
    found.shiftMm = shiftMm;
    found.skipped = belt_scan::retouchShowsSkip(shiftMm);
    return true;
}

// Finds the pass's stop. On true the carriage still pushes on it or has just
// come off it. False when the pass is over.
bool findStop(Pass &pass, int16_t sign, StopFound &found) {
    pass.startedAt = stepper->getCurrentPosition();
    pass.weakPush = {};
    const int32_t target = round(sign * Config::Driver::maxStrokeSteps);
    pass.startClock();
    for (;;) {
        found = StopFound{};
        found.last = approachStop(pass, target, seekHz);
        if (found.last.end == SeekEnd::Over) return false;
        if (found.last.end == SeekEnd::Weak ||
            (found.last.end == SeekEnd::Nothing && pass.weakPush.seen()))
            return lookAtWeakPush(pass, sign, found);
        if (found.last.end == SeekEnd::Nothing || found.last.end == SeekEnd::TooLong) {
            failWithoutStop(pass, found.last);
            return false;
        }
        found.at = found.last.stoppedAt;
        found.touches = touchesNow();
        // A belt that skips homes on the furthest the command went (Alex,
        // 2026-12-13). Touching again would tell nothing more.
        found.skipped = found.last.end == SeekEnd::Slip;
        if (found.skipped || found.touches.perStop < 2) break;

        // The first touch runs up to a millimetre into the stop, harder than
        // a loose belt holds, and trips its limit even where the belt skips.
        // Touch again slowly: a tooth that skipped has moved the stop.
        const Approach first = found.last;
        if (!moveAndWait(pass, found.at - sign * backOffSteps)) return false;
        logApproach(pass, 1, found.touches, first);
        vTaskDelay(pdMS_TO_TICKS(150));
        if (stillPushes(pass, found)) return touchAgainForSure(pass, sign, found);
        found.last = approachStop(pass, found.at + sign * slowTouchPastSteps, slowTouchHz);
        found.touch = 2;
        if (found.last.end == SeekEnd::Over) return false;
        if (found.last.end == SeekEnd::TooLong) {
            failWithoutStop(pass, found.last);
            return false;
        }
        if (found.last.end == SeekEnd::Nothing) {
            // No stop there: something gave way, or the first reading was
            // wrong. The carriage stands free; look further on.
            Serial.printf("HOMING_RETOUCH pass=%u firstMm=%.2f nothing there, seeking on\n", pass.pass,
                          inMm(found.at));
            continue;
        }
        found.shiftMm = sign * inMm(found.last.stoppedAt - found.at);
        found.skipped = found.last.end == SeekEnd::Slip || belt_scan::retouchShowsSkip(found.shiftMm);
        if (!found.skipped) return true;
        found.at = found.last.stoppedAt;
        break;
    }
    // Nothing has looked at that place from in front yet.
    if (pass.useHat) return true;
    if (!moveAndWait(pass, found.at - sign * backOffSteps)) return false;
    vTaskDelay(pdMS_TO_TICKS(150));
    return !stillPushes(pass, found) || touchAgainForSure(pass, sign, found);
}

void runHomingPass(const HomingTaskContext &context) {
    if (!motorHomingTicketCurrent(context.ticket)) return;
    if (!pauseMqttForHoming(context.ticket)) {
        ESP_LOGE("Homing", "Could not prepare homing network resources.");
        failHoming(context, motor_safety_text::unexplained());
        return;
    }
    if (!motorHomingTicketCurrent(context.ticket)) return;
    Pass pass(context);
    if (!prepareHoming(pass)) {
        ESP_LOGE("Homing", "Motor did not become stationary before homing setup.");
        failHoming(pass, motor_safety_text::unexplained());
        return;
    }
    if (!motorHomingTicketCurrent(pass.ticket)) return;
#ifdef AJ_DEVELOPMENT_HARDWARE
    if (!countFromHere(pass)) return;
    stateMachine->process_event(HomingPassDone{pass.ticket, pass.pass});
    return;
#endif
    if (!motorSafetyCanEnableOutputs()) {
        failHomingForSafety(pass);
        return;
    }
    if (!motorHomingTicketCurrent(pass.ticket)) return;
    if (pass.useHat) {
        // A drive tuning session may have left the servo's gains or output
        // cap changed (a stop, an error, or a restart the motor stayed
        // powered through). Homing runs on the drive's own values.
        if (!driveTuning::restoreAndWait(1500)) {
            failHoming(pass, motor_safety_text::Homing::SettingsNotReset);
            return;
        }
        if (!motorHomingTicketCurrent(pass.ticket)) return;
        // The Force Limit may have left the servo's output capped (a restart
        // during play, or a new home after it). Finding the end stops takes
        // the servo's whole output.
        if (!forceLimit::releaseDriveCap(1500)) {
            failHoming(pass, motor_safety_text::Homing::ForceCapNotReset);
            return;
        }
        OssmHatTelemetry sample;
        if (!waitForReading(pass, sample)) return;
    } else if (ossmHatDetected()) {
        failHoming(pass, motor_safety_text::Homing::HatAppeared);
        return;
    }
    if (!motorHomingTicketCurrent(pass.ticket)) return;
    bench_restart::begins(bench_restart::Motor);  // BENCH ONLY
    restartRest::rodMayMove();
    if (!enableMotorSafetyHomingOutputs(pass.ticket)) {
        failHomingForSafety(pass);
        return;
    }
    // A servo that was left pressing on a stop is stepped off it first: the
    // pass takes its start reading from a carriage that stands free. The
    // supply is judged then too, because a press pulls it down.
    if (pass.useHat && (!unloadRestingPress(pass) || !supplyAllows(pass))) return;
    if (!pass.useHat && !leaveLastStop(pass)) return;
    const bool backward = pass.pass == 2;
    // The first pass goes back by its own count, fast, to where it starts now.
    // An older count need not fit the carriage any more: the motor lost its
    // supply while this board ran on, somebody moved the rod, or the press
    // above had the command behind a stop. The way back would then end in a
    // stop. The second pass measures the stroke with the first one's count.
    if (!backward && !countFromHere(pass)) return;
    if (pass.useHat && !beginMotorFeedbackHomingPass(pass.ticket)) {
        failWithoutReadings(pass, "to start from");
        return;
    }
    const int16_t sign = backward ? 1 : -1;
    const float parkExtensionMm = UserConfig::afterHomingPositionMm.load();
    StopFound found;
    if (!findStop(pass, sign, found)) return;
    if (found.skipped) beltSlipped.store(true);
    // Off the stop at once: an external guard on the servo's bus allows a
    // contact 200 ms.
    const int32_t retreat = found.at - sign * Config::Driver::homingOffsetMn;
    if (!leaveStop(pass, retreat)) return;
    logApproach(pass, found.touch, found.touches, found.last);
    if (found.touch == 2)
        Serial.printf("HOMING_RETOUCH pass=%u shiftMm=%.2f skip=%d\n", pass.pass, found.shiftMm,
                      found.skipped ? 1 : 0);
    // Reading the count takes a lock of its own: not inside the commit's. The
    // first pass measures its way back, the second the stroke.
    const int32_t stoppedPosition = stepper->getCurrentPosition() - (backward ? 0 : pass.startedAt);
    if (!commitMotorHomingState(pass.ticket, [&] {
        calibration.measuredStrokeSteps = homing_logic::calculateMeasuredStroke(
            stoppedPosition, Config::Driver::maxStrokeSteps);
        return true;
    })) return;
    if (pass.useHat) finishMotorFeedbackHomingPass(pass.ticket);
    if (!countFromHere(pass)) return;
    if (pass.useHat && !rebaseMotorFeedbackAtHome(pass.ticket) && backward) {
        failHoming(pass, motor_safety_text::Homing::NoReference);
        return;
    }
    if (!motorHomingTicketCurrent(pass.ticket)) return;
    // The first pass goes back to where it started, fast, on every board
    // (Alex, 2026-12-15): the second seeks from there.
    const int32_t rest = homing_logic::calculatePostHomingPosition(
        sign, calibration.measuredStrokeSteps, parkExtensionMm, Config::Driver::stepsPerMM);
    if (!moveAndWait(pass, rest)) return;
    if (!commitMotorHomingState(pass.ticket, [] { setHomingActive(false, false); return true; })) return;
    if (backward) feedbackTimingMilestone(feedback_timing::Milestone::HomingDone);
    ESP_LOGW("Homing", "Pass %u done: stack left=%u of %u", pass.pass,
             static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)), static_cast<unsigned>(taskStackBytes));
    stateMachine->process_event(HomingPassDone{pass.ticket, pass.pass});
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
    auto *context = new (std::nothrow) HomingTaskContext{ticket, pass, ossmHatDetected()};
    BaseType_t created = pdFAIL;
    for (int attempt = 0; context != nullptr && attempt < 20 && created != pdPASS; ++attempt) {
        if (attempt > 0) vTaskDelay(pdMS_TO_TICKS(250));
        if (!motorHomingTicketCurrent(ticket)) break;
        created = xTaskCreatePinnedToCore(startHomingTask, "startHomingTask",
            taskStackBytes, context, configMAX_PRIORITIES - 1,
            &Tasks::runHomingTaskH, Tasks::operationTaskCore);
    }
    if (created == pdPASS) return;
    delete context;
    if (commitMotorHomingState(ticket, [] { taskCreationFailed.store(true); return true; })) {
        errorState.set(ui::strings::homingTookTooLong);
        const HomingTaskContext failed{ticket, pass, ossmHatDetected()};
        failHoming(failed, ui::strings::homingTookTooLong);
    }
}

}  // namespace

void startHoming() {
    // First instruction reserves this request. No asynchronous work may adopt
    // a later ticket after a stop, even if task creation or setup takes seconds.
    bench_restart::begins(bench_restart::Home);  // BENCH ONLY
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
    logHomeDropped("motor stopped answering after the last home (position reference lost)");
    return true;
}

bool isStrokeTooShort() {
    if (calibration.measuredStrokeSteps > Config::Driver::minStrokeLengthMm) {
        return false;
    }
    errorState.set(ui::strings::strokeTooShort);
    return true;
}

}  // namespace homing
