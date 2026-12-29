#include "forceLimit.h"

#include <Arduino.h>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <esp_timer.h>
#include <nvs.h>

#include "constants/Config.h"
#include "drive_cap_logic.h"
#include "fast_code.h"
#include "force_estimate_logic.h"
#include "force_gauge_logic.h"
#include "force_limit_logic.h"
#include "hat_features.h"
#include "ossm/state/settings.h"
#include "services/driveGuard.h"
#include "services/leadLimit.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/motorMotion.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/stepper.h"

namespace forceLimit {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
force_limit::Limiter limiter;
// millis() of the yield nobody has taken yet, 0 for none (a yield at
// exactly 0 ms is stored as 1).
std::atomic<uint32_t> yieldAtMs{0};
std::atomic<bool> restartPending{false};
// A play mode owns the motor: from restart() until the menu or an error page.
std::atomic<bool> playing{false};
force_limit::Pace pace;  // only the reading timer touches it
std::atomic<float> scale{1.0f};
std::atomic<float> lastAmps{0.0f};
// Highest reading since the play screen last asked (see takePeakPercent).
std::atomic<float> peakAmps{0.0f};
std::atomic<bool> extendingNow{false};
// Top speed in steps per second: a larger step between two samples is the
// counter being set, not travel.
force_limit::TravelDirection travel{
    60, static_cast<uint32_t>(Config::Driver::maxSpeedMmPerSecond * Config::Driver::stepsPerMM)};
std::atomic<bool> started{false};
esp_timer_handle_t timer = nullptr;
// The force gauge's level. Only the reading timer touches the meter;
// everyone else reads gaugeAmps.
force_gauge::Meter gauge;
std::atomic<float> gaugeAmps{0.0f};
// What the readings are judged against (force_limit_logic.h): the part of a
// reading above what free travel draws at the carriage's recent speed.
force_limit::RecentSpeed recentSpeed;
// For the settings scale while the cap is in control: the running floor and
// the settled supply voltage, as the cap controller sees them.
std::atomic<float> floorPercentNow{NAN};
std::atomic<float> supplyVoltsNow{NAN};
// Stiffness: how much further a free carriage trails its command (1 = stock).
std::atomic<float> lagScaleNow{1.0f};
// Stiffness: the drive's position and speed gains as shares of its own.
std::atomic<float> positionShareNow{1.0f};
std::atomic<float> speedShareNow{1.0f};

// The force reading (force_estimate_logic.h). The constants can be changed
// over USB serial on development builds, so the timer copies them under a
// lock; everything else here belongs to the timer.
std::atomic<uint8_t> sourceNow{static_cast<uint8_t>(force_estimate::Source::Blend)};
portMUX_TYPE estimateMux = portMUX_INITIALIZER_UNLOCKED;
force_estimate::Constants estimateConstants;
force_estimate::AccelFilter accelFilter;
force_estimate::DutyOffset dutyOffset;
force_estimate::CatchUp catchUp;
uint32_t estimatedSequence = 0;  // the telemetry reading last estimated
float blendLoad = NAN;            // ...and its push, as held supply amps
bool followingErrorAsked = false;
ForceReading lastReading;  // under estimateMux

// Enforcement in the motor (drive_cap_logic.h). Only the reading timer
// touches the controller; everything else goes through these.
std::atomic<bool> inMotor{false};        // the cap is in control now
std::atomic<bool> yieldIsHold{false};    // the stored yield came from a hold
std::atomic<bool> takenIsHold{false};    // ...and so did the one last taken
// A taken yield is followed by the mode's brake, whose steep ramp is not
// something the pattern asks the motor for. millis() of the yield last
// taken, 0 for none.
std::atomic<uint32_t> yieldTakenAtMs{0};
constexpr uint32_t brakeWindowMs = 450;
std::atomic<bool> pressingNow{false};
std::atomic<float> lagNow{0.0f};
// The carriage's measured position in the step counter's frame, in steps,
// while the cap is in control (heldCarriage).
std::atomic<float> carriageStepsNow{NAN};
// The rest of that reading, for heldCarriage (under `mux`).
held_stroke::Carriage carriageReading;
std::atomic<uint32_t> holdCount{0};
#if OSSM_HAT_SERIAL_BACKEND
drive_cap::Controller capController;
StepperFrame capFrame = StepperFrame::Native;  // of its last tick
// The servo's own cap (register 0x18), 0 until it was read.
std::atomic<uint16_t> capOriginal{0};
// The cap may be lowered: the servo's own value is on record for a restart.
std::atomic<bool> capArmed{false};
// A lowered cap may have outlived a restart, or was requested in this boot:
// homing puts the servo's own value back first.
std::atomic<bool> capRestoreOwed{false};
// Homing is waiting for the servo's own cap: ask for it, whatever else.
std::atomic<bool> capRelease{false};
// Play has ended: the servo's own cap goes back once the carriage is free.
std::atomic<bool> capResting{false};
// What NVS holds: the servo's own cap as last recorded, 0 for none.
std::atomic<uint16_t> capStored{0};
std::atomic<bool> capBootChecked{false};
// The constant-pressure hold's cap (setPressureCapPercent): a cap at the
// reference supply, NAN for none, and the register value it came to.
std::atomic<float> pressureReference{NAN};
std::atomic<uint16_t> pressureRegister{0};
// The belt tension test's cap (register value), 0 when the test is not
// running. Takes the controller's place while the cap is armed and not
// resting.
std::atomic<uint16_t> capFixed{0};

constexpr const char *capNamespace = "ossmHat";
constexpr const char *capKey = "outputCap";

uint16_t readStoredCap() {
    nvs_handle_t handle;
    if (nvs_open(capNamespace, NVS_READONLY, &handle) != ESP_OK) return 0;
    uint16_t value = 0;
    if (nvs_get_u16(handle, capKey, &value) != ESP_OK) value = 0;
    nvs_close(handle);
    return value;
}

bool writeStoredCap(uint16_t value) {
    nvs_handle_t handle;
    if (nvs_open(capNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool stored = nvs_set_u16(handle, capKey, value) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return stored;
}

bool capValueUsable(uint16_t value) {
    // A servo set to less than a tenth of its output is not one to cap.
    return value >= 100 && value <= drive_cap::maximumRegister + 9;
}

// Once the servo's cap has been read: what its own value is. The register
// may still hold a cap this firmware wrote before a restart the motor stayed
// powered through (drive_cap::originalAtBoot).
void learnCapOriginal(const OssmHatOutputCap &bus) {
    if (capOriginal.load() != 0 || bus.known == 0 || bus.writes != 0) return;
    const uint16_t original = drive_cap::originalAtBoot(capStored.load(), bus.known);
    if (!capValueUsable(original)) return;
    capOriginal = original;
    if (original > bus.known) capRestoreOwed = true;
}

// At a play mode's entry, from its own task: record the servo's own cap so a
// restart can put it back, then allow lowering it. One flash write per
// machine, and one more whenever the servo's own value changes.
void armCap() {
    // While the last mode's rest is still handing the cap back, it stays
    // armed: the lock keeps the reading timer from ending that rest meanwhile.
    portENTER_CRITICAL(&mux);
    capResting = false;
    const bool armed = capArmed.load();
    portEXIT_CRITICAL(&mux);
    if (armed) return;
    const OssmHatOutputCap bus = getOssmHatOutputCap();
    const uint16_t original = capOriginal.load();
    if (!bus.possible || original == 0) return;
    if (capStored.load() != original) {
        if (!writeStoredCap(original)) return;
        capStored = original;
    }
    capRestoreOwed = true;
    capArmed = true;
}

uint16_t capOriginalNow() { return capOriginal.load(); }
const drive_cap::Model &capModel() { return capController.model(); }

uint32_t capSampleAgeMs(uint32_t baudRate) {
    // A telemetry reply is 25 bytes; its reading is that old on arrival.
    if (baudRate < 1200) return 0;
    return 25U * 10U * 1000U / baudRate + 1U;
}
#endif

struct Reading {
    uint32_t sequence = 0;
    float amps = NAN;
    float speedMmS = NAN;
    float volts = NAN;
    float speedRpm = NAN;
    float dutyPercent = NAN;
    bool followingErrorKnown = false;
    int32_t followingErrorCounts = 0;
    uint32_t followingErrorAtMs = 0;
    float followingErrorSpeedMmS = NAN;
};

constexpr float mmPerRevolution = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

OSSM_FAST_CODE bool readHat(Reading &out) {
#if OSSM_HAT_SERIAL_BACKEND
    OssmHatTelemetry sample;
    if (!readOssmHatTelemetry(sample)) return false;
    out.sequence = sample.sequence;
    out.amps = sample.currentAmps;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.volts = sample.voltageVolts;
    out.speedRpm = sample.speedRpm;
    out.dutyPercent = sample.outputPercent;
    out.followingErrorKnown = sample.followingErrorKnown;
    out.followingErrorCounts = sample.followingErrorCounts;
    out.followingErrorAtMs = sample.followingErrorAtMs;
    out.followingErrorSpeedMmS = sample.followingErrorSpeedRpm / 60.0f * mmPerRevolution;
#else
    const auto sample = ossm_hat::telemetry();
    out.sequence = sample.sampledMs;
    out.amps = sample.currentAmps;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.volts = sample.voltage;
    out.speedRpm = sample.speedRpm;
    out.dutyPercent = sample.outputPercent;
    // The ALT board's reader does not read registers 0x0C/0x0D: the winding
    // current alone.
#endif
    return true;
}

// The shared step counter, read from the esp_timer task.
OSSM_FAST_CODE bool carriageCounter(int32_t &position) {
    FastAccelStepper *pulse = getMotorPulseStepper();
    if (pulse == nullptr) return false;
    position = pulse->getCurrentPosition();
    return true;
}

// The ceiling for the part of a reading that free travel does not explain,
// where the limit is enforced from the readings. NAN when the limit is off.
// The setting in force: the user's, or the thermal guard's when that is
// lower (services/driveGuard.h). Never above the user's.
std::atomic<int> guardPercentNow{100};

OSSM_FAST_CODE float effectivePercent() {
    const float user = settings.force;
    const int guard = guardPercentNow.load();
    return guard < 100 && guard < user ? static_cast<float>(guard) : user;
}

OSSM_FAST_CODE float ceilingNow() {
    return force_limit::ceilingAmps(effectivePercent(), Config::Hat::forceLimitMinimumAmps,
                                    Config::Hat::forceLimitMaximumAmps);
}

// The setting as the share of the range it asks for; NAN when off.
OSSM_FAST_CODE float limitShareNow() {
    const float percent = effectivePercent();
    return force_limit::enabled(percent) ? force_limit::shareOfPercent(percent) : NAN;
}

// Where a reading (already less free travel) sits on the setting's own 0-100
// scale. While the servo's cap is in control, that is the setting at which a
// held carriage would draw it; elsewhere, the setting whose ceiling it meets.
int percentOnScale(float amps) {
#if OSSM_HAT_SERIAL_BACKEND
    const uint16_t original = capOriginalNow();
    if (inMotor.load() && original != 0)
        return force_limit::percentOfShare(drive_cap::shareOfAmps(
            capModel(), amps, original / 10.0f, supplyVoltsNow.load(), floorPercentNow.load()));
#endif
    return force_limit::percentOfAmps(amps, Config::Hat::forceLimitMinimumAmps,
                                      Config::Hat::forceLimitMaximumAmps);
}

// Nothing depends on a reading within 5 ms: no limit is set, the servo has its
// own cap back, and nothing moves or is about to. Only the gauge and the
// screen still use the readings then.
OSSM_FAST_CODE bool atRest() {
    if (playing.load() || restartPending.load() || force_limit::enabled(settings.force)) return false;
#if OSSM_HAT_SERIAL_BACKEND
    if (capArmed.load() || capRestoreOwed.load() || capRelease.load() || capResting.load()) return false;
#endif
    if (motorHomingSessionActive()) return false;
    FastAccelStepper *pulse = getMotorPulseStepper();
    return pulse == nullptr || !pulse->isRunning();
}

#if OSSM_HAT_SERIAL_BACKEND
OSSM_FAST_CODE_WHOLE drive_cap::Controller::Output capTick(const drive_cap::Controller::Input &in) {
    return capController.tick(in);
}
#endif

OSSM_FAST_CODE_WHOLE force_estimate::Estimate estimateForce(const force_estimate::Constants &constants,
                                                            const force_estimate::Input &in) {
    return force_estimate::estimate(constants, in);
}

// One reading every 5 ms, every 50 ms at rest, from the shared esp_timer task:
// no task or stack of its own, because internal RAM is what this firmware runs
// short of. Nothing here blocks or allocates.
OSSM_FAST_CODE void watch(void *) {
    if (!pace.due(atRest())) return;
    if (!motor::hasHat()) {
        scale = 1.0f;
        yieldAtMs = 0;
        gauge.reset();
        gaugeAmps = 0.0f;
        return;
    }
    const float ceiling = ceilingNow();
    const uint32_t now = millis();
    // Only an extending stroke is cut short. The step counter says which way
    // the carriage is going; extension counts up in the Stroke Engine frame.
    // No direction, and so no yield, while homing owns the counter, or when a
    // mode entry moved the counter into its other frame during this read.
    int32_t position = 0;
    bool extending = false;
    bool haveCounter = false;
    const StepperFrame frame = stepperFrame;
    if (motorHomingSessionActive() || !carriageCounter(position) || stepperFrame != frame) {
        travel.reset();
    } else {
        haveCounter = true;
        travel.sample(position, frame == StepperFrame::StrokeEngine, now);
        extending = travel.extending();
    }
    extendingNow = extending;
    const bool restarting = restartPending.exchange(false);
    bool holding = false;
#if OSSM_HAT_SERIAL_BACKEND
    {
        const OssmHatOutputCap bus = getOssmHatOutputCap();
        learnCapOriginal(bus);
        const uint16_t original = capOriginal.load();
        const bool homing = motorHomingSessionActive();
        const bool counter = !homing && haveCounter;
        // Along the extension axis: the Stroke Engine frame counts it up.
        const float axis = frame == StepperFrame::StrokeEngine ? 1.0f : -1.0f;
        drive_cap::Controller::Input in;
        in.nowMs = now;
        in.counterValid = counter;
        in.commandedMm = axis * static_cast<float>(position) / Config::Driver::stepsPerMM;
        in.extending = extending;
        in.limitShare = limitShareNow();
        in.resting = capResting.load();
        in.otherCap = capFixed.load() != 0 || std::isfinite(pressureReference.load());
        in.original = original;
        FastAccelStepper *pulse = getMotorPulseStepper();
        const uint32_t takenAt = yieldTakenAtMs.load();
        const bool braking = takenAt != 0 && now - takenAt < brakeWindowMs;
        if (counter && pulse != nullptr && pulse->isRampGeneratorActive() && !braking) {
            in.planned = true;
            // The mode's own speed, not the pulse engine's: while Warm Up
            // Mode's lead limit holds the pulses slower, sizing the cap's
            // running floor by the held speed lowered the cap, which slowed
            // the carriage, which held the pulses slower still.
            const uint32_t modeHz = motorGuardedSpeedHz();
            const uint32_t pulseMilliHz = pulse->getSpeedInMilliHz();
            in.plannedSpeedMmS = (modeHz != 0 && uint64_t{modeHz} * 1000 > pulseMilliHz
                                      ? static_cast<float>(modeHz)
                                      : pulseMilliHz / 1000.0f) /
                                 Config::Driver::stepsPerMM;
            in.plannedAccelMmS2 = pulse->getAcceleration() / Config::Driver::stepsPerMM;
            in.remainingMm = static_cast<float>(pulse->targetPos() - position) / Config::Driver::stepsPerMM;
            in.targetMm = axis * static_cast<float>(pulse->targetPos()) / Config::Driver::stepsPerMM;
        }
        MotorPositionSample measured;
        if (counter && readMotorPositionSample(measured) && stepperFrame == frame) {
            in.sampleValid = true;
            in.sequence = measured.sequence;
            in.sampledAtMs = measured.sampledAtMs;
            in.sampleAgeMs = capSampleAgeMs(bus.baudRate);
            in.measuredMm = axis * measured.positionMm;
            in.volts = measured.voltageVolts;
        }
        // The mode's own task sets the frame a moment after the mode has
        // opened. A position in the last one says nothing in this one.
        if (restarting || frame != capFrame) capController.restart();
        capFrame = frame;
        capController.setLagScale(lagScaleNow.load());
        const auto out = capTick(in);
        floorPercentNow = capController.floorPercent();
        supplyVoltsNow = capController.supplyVolts();
        pressingNow = out.pressing;
        lagNow = out.lagMm;
        // Warm Up Mode's lead limit eases the pulses while the carriage is
        // behind them (services/leadLimit.h), from this same reading.
        if (leadLimit::due())
            leadLimit::tick(now, in.sampleValid, in.sequence, out.lagMm, in.measuredMm,
                            in.sampledAtMs - in.sampleAgeMs, lagScaleNow.load(),
                            counter && frame == StepperFrame::StrokeEngine);
        const uint16_t simCap = leadLimit::simulatedCap(now, in.sampleValid, in.measuredMm);
        holdCount = capController.holds();
        const bool armed = capArmed.load() && original != 0;
        // Without a reading of where the carriage is, a held carriage cannot
        // be told from a free one: the servo keeps its own cap and the
        // current reading does the limiting.
        const bool control = armed && !homing && bus.possible && in.sampleValid;
        // The constant-pressure hold sets the cap itself (setPressureCapPercent),
        // scaled by the settled supply like every other cap, never above the
        // servo's own and with units digit 0 (drive_cap::toRegister). It
        // needs no carriage reading: the cap is the pressure.
        const float pressure = pressureReference.load();
        uint16_t pressureCap = 0;
        if (std::isfinite(pressure) && original != 0)
            pressureCap = drive_cap::toRegister(
                std::floor(drive_cap::fromReference(capModel(), pressure, capController.supplyVolts()) + 0.5f),
                original);
        pressureRegister = pressureCap;
        if (capRelease.load() && original != 0) requestOssmHatOutputCap(original, true);
        else if (!armed) requestOssmHatOutputCap(0, false);
        else if (homing) requestOssmHatOutputCap(original, false);
        else if (capFixed.load() != 0 && !in.resting) requestOssmHatOutputCap(capFixed.load(), true);
        else if (simCap != 0 && armed && bus.possible)
            // Development builds' simulated obstacle (`lead sim`).
            requestOssmHatOutputCap(simCap < original ? simCap : original, true);
        else if (pressureCap != 0 && bus.possible)
            requestOssmHatOutputCap(pressureCap, bus.known == 0 || pressureCap < bus.known);
        else if (control && out.cap != 0) requestOssmHatOutputCap(out.cap, out.urgent);
        // Otherwise the last request stands. A cap is never raised because
        // the readings stopped: the carriage may be held against something.
        // Play is over and the servo has its own cap again, with no write of
        // a lower one on its way: nothing is requested until a play mode arms
        // the cap, which may be just now.
        if (in.resting && armed && pressureCap == 0 && !out.pressing && bus.known >= original &&
            bus.wanted == original) {
            portENTER_CRITICAL(&mux);
            if (capResting.load()) {
                capArmed = false;
                capRestoreOwed = false;
                capResting = false;
            }
            portEXIT_CRITICAL(&mux);
        }
        holding = control && !in.resting && !bus.unreliable && std::isfinite(ceiling);
        inMotor = holding;
        carriageStepsNow = holding ? measured.positionMm * Config::Driver::stepsPerMM : NAN;
        {
            // Along the extension axis, which the Stroke Engine counts up.
            held_stroke::Carriage reading;
            if (holding) {
                reading.sequence = out.sequence;
                reading.lagSteps = out.lagMm * Config::Driver::stepsPerMM;
                reading.stepsPerSecond = out.measuredMmS * Config::Driver::stepsPerMM;
                reading.gainStepsPerSecond2 = out.gainMmS2 * Config::Driver::stepsPerMM;
            }
            portENTER_CRITICAL(&mux);
            carriageReading = reading;
            portEXIT_CRITICAL(&mux);
        }
        if (holding && out.holdYield) {
            yieldIsHold = true;
            yieldAtMs = now ? now : 1;
        }
    }
#endif
    Reading reading;
    const bool fresh = readHat(reading);
    // What free travel draws at the carriage's recent speed is not load. A
    // carriage that cannot keep up with a short fast stroke draws what the
    // commanded speed costs, so the faster of the two is looked up.
    float commandedMmS = 0;
    if (FastAccelStepper *pulse = getMotorPulseStepper())
        commandedMmS = pulse->getCurrentSpeedInMilliHz() / 1000.0f / Config::Driver::stepsPerMM;
    const float supplyLoad =
        fresh ? force_limit::aboveFreeTravel(
                    reading.amps,
                    recentSpeed.update(force_limit::travelSpeedMmS(reading.speedMmS, commandedMmS), now),
                    reading.volts)
              : NAN;
    // The force reading: the push the blend estimates, on the same scale.
    // Without duty, supply and speed it falls back to the supply current.
    const auto source = static_cast<force_estimate::Source>(sourceNow.load());
    // Worked out once per telemetry reading (about every 20 ms), not on
    // every 5 ms pass: this runs on the shared esp_timer task.
    if (fresh && reading.sequence != estimatedSequence) {
        estimatedSequence = reading.sequence;
        portENTER_CRITICAL(&estimateMux);
        const force_estimate::Constants constants = estimateConstants;
        portEXIT_CRITICAL(&estimateMux);
        accelFilter.update(reading.speedMmS, now);
        dutyOffset.update(reading.dutyPercent, reading.speedRpm, reading.amps);
        const float duty = reading.dutyPercent - dutyOffset.percent();
        force_estimate::Input in;
        in.dutyPercent = duty;
        in.volts = reading.volts;
        in.speedRpm = reading.speedRpm;
        in.supplyAmps = reading.amps;
        in.accelMmS2 = accelFilter.mmS2();
        in.catchingUp = catchUp.update(constants, in.accelMmS2,
                                       reading.followingErrorKnown ? reading.followingErrorCounts : 0, now);
        in.haveFollowingError = reading.followingErrorKnown;
        in.followingErrorCounts = reading.followingErrorCounts;
        in.followingErrorAgeMs = reading.followingErrorKnown ? now - reading.followingErrorAtMs : UINT32_MAX;
        in.followingErrorSpeedMmS = reading.followingErrorSpeedMmS;
        in.positionShare = positionShareNow.load();
        in.speedShare = speedShareNow.load();
        const auto estimate = estimateForce(constants, in);
        blendLoad = estimate.valid ? estimate.heldAmps : NAN;
        const float load = source == force_estimate::Source::Blend && estimate.valid ? estimate.heldAmps
                                                                                     : supplyLoad;
#if OSSM_HAT_SERIAL_BACKEND
        // The following error comes with every reading only while it counts:
        // a slow carriage, with a margin so it is there when the carriage
        // slows down. Four more bytes a read (ossmHat.h).
        const bool want = source == force_estimate::Source::Blend && estimate.valid &&
                          estimate.speedMmS < constants.feNoneAboveMmS * 1.25f;
        if (want != followingErrorAsked) {
            followingErrorAsked = want;
            requestOssmHatFollowingError(want);
        }
#endif
        ForceReading out;
        out.available = true;
        out.source = source;
        out.sequence = reading.sequence;
        out.atMs = now;
        out.dutyPercent = reading.dutyPercent;
        out.dutyOffsetPercent = dutyOffset.percent();
        out.dutyOffsetLearned = dutyOffset.learned();
        out.volts = reading.volts;
        out.speedRpm = reading.speedRpm;
        out.supplyAmps = reading.amps;
        out.accelMmS2 = in.accelMmS2;
        out.followingErrorKnown = reading.followingErrorKnown;
        out.followingErrorCounts = reading.followingErrorCounts;
        out.followingErrorAgeMs = in.followingErrorAgeMs;
        out.followingErrorWanted = followingErrorAsked;
        out.catchingUp = in.catchingUp;
        out.positionShare = in.positionShare;
        out.speedShare = in.speedShare;
        out.estimate = estimate;
        out.supplyLoadAmps = std::isfinite(supplyLoad) ? supplyLoad : 0.0f;
        out.loadAmps = std::isfinite(load) ? load : 0.0f;
        out.fitOhms = force_estimate::fitOhms(duty, reading.volts, reading.amps, reading.speedRpm);
        out.fitKe = force_estimate::fitKe(duty, reading.volts, reading.amps, reading.speedRpm, constants.ohms);
        portENTER_CRITICAL(&estimateMux);
        lastReading = out;
        portEXIT_CRITICAL(&estimateMux);
    }
    const float load =
        fresh && source == force_estimate::Source::Blend && std::isfinite(blendLoad) ? blendLoad : supplyLoad;
    gaugeAmps = gauge.update(load, now);
    bool yield = false;
    portENTER_CRITICAL(&mux);
    if (restarting) limiter.reset();
    // In the motor, the cap bounds the push and the hold above ends the
    // stroke; the current reading only keeps watch over the readings.
    // Elsewhere the reading decides, by the supply current until the
    // motor-side one has been tested there (hat_features.h).
    const float deciding = hat_features::image.forceReadingDecides ? load : supplyLoad;
    if (fresh) yield = limiter.sample(reading.sequence, now, deciding, ceiling, extending && !holding);
    limiter.tick(now, ceiling);
    const float next = limiter.speedScale();
    portEXIT_CRITICAL(&mux);
    scale = next;
    if (fresh) {
        lastAmps = reading.amps;
        if (std::isfinite(load) && load > peakAmps.load()) peakAmps = load;
    }
    // The mode that owns the motor takes the yield from its own task.
    if (yield) {
        yieldIsHold = false;
        yieldAtMs = now ? now : 1;
    }
}

}  // namespace

void begin() {
    // Created at boot, while the heap is still unfragmented: a small block
    // allocated later can split the large one that TLS and the pairing
    // worker need. It only runs once a HAT answers.
    if (timer != nullptr) return;
    esp_timer_create_args_t arguments = {};
    arguments.callback = watch;
    arguments.dispatch_method = ESP_TIMER_TASK;
    arguments.name = "forceLimit";
    if (esp_timer_create(&arguments, &timer) != ESP_OK) {
        timer = nullptr;
        ESP_LOGE("ForceLimit", "Could not create the force limit timer");
    }
#if OSSM_HAT_SERIAL_BACKEND
    if (!capBootChecked.exchange(true)) capStored = readStoredCap();
#endif
}

bool available() {
    if (timer == nullptr || !motor::hasHat()) return false;
    // The readings start the first time a HAT answers, so a machine without
    // one never runs the timer.
    if (!started.exchange(true) && esp_timer_start_periodic(timer, 5000) != ESP_OK) {
        started = false;
        ESP_LOGE("ForceLimit", "Could not start the force limit readings");
    }
    return started.load();
}

bool active() { return available() && std::isfinite(ceilingNow()); }

float speedScale() { return available() ? scale.load() : 1.0f; }

bool takeYield() {
    // A yield belongs to the stroke that was running when the ceiling was
    // passed. A mode that was paused then must not end a later stroke with it.
    const uint32_t at = yieldAtMs.exchange(0);
    // The stroke may have finished between the reading and this call: a
    // retraction that has already begun is left alone.
    const uint32_t now = millis();
    if (!force_limit::yieldUsable(at, now, extendingNow.load())) return false;
    takenIsHold = yieldIsHold.load();
    yieldTakenAtMs = now ? now : 1;
    return true;
}

bool yieldWaits() { return takenIsHold.load(); }

held_stroke::Carriage heldCarriage() {
    held_stroke::Carriage out;
    const float steps = carriageStepsNow.load();
    out.known = inMotor.load() && std::isfinite(steps);
    out.pressing = out.known && pressingNow.load();
    out.steps = out.known ? steps : 0.0f;
    if (out.known) {
        portENTER_CRITICAL(&mux);
        const held_stroke::Carriage reading = carriageReading;
        portEXIT_CRITICAL(&mux);
        out.sequence = reading.sequence;
        out.lagSteps = reading.lagSteps;
        out.stepsPerSecond = reading.stepsPerSecond;
        out.gainStepsPerSecond2 = reading.gainStepsPerSecond2;
    }
    return out;
}

bool releaseDriveCap(uint32_t timeoutMs) {
#if OSSM_HAT_SERIAL_BACKEND
    // Nothing was lowered in this boot, and this board never recorded a cap
    // to lower: homing starts at once.
    if (!capArmed.load() && !capRestoreOwed.load() && capStored.load() == 0) return true;
    // The readings learn the servo's own cap; make sure they run.
    available();
    const uint32_t start = millis();
    bool released = false;
    for (;;) {
        const OssmHatBusMode mode = getOssmHatBusMode();
        // No HAT, another master on the bus, or a drive in RS-485 control:
        // this board never lowered the cap there and cannot write it.
        if (mode != OssmHatBusMode::StepDir) {
            released = true;
            break;
        }
        const OssmHatOutputCap bus = getOssmHatOutputCap();
        const uint16_t original = capOriginal.load();
        if (original != 0 && bus.known >= original) {
            released = true;
            break;
        }
        // A servo whose own cap is too low to work with is never capped.
        if (original == 0 && bus.known != 0 && bus.writes == 0 &&
            !capValueUsable(drive_cap::originalAtBoot(capStored.load(), bus.known))) {
            released = true;
            break;
        }
        // watch() sends the request, so nothing else can replace it.
        capRelease = true;
        if (millis() - start >= timeoutMs) {
            ESP_LOGE("ForceLimit", "The servo's output cap could not be put back (%u of %u)",
                     static_cast<unsigned>(bus.known), static_cast<unsigned>(original));
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (released) {
        // Nothing is requested again until a play mode arms the cap.
        capArmed = false;
        capRestoreOwed = false;
        pressureReference = NAN;
    }
    capRelease = false;
    return released;
#else
    (void)timeoutMs;
    return true;
#endif
}

int takePeakPercent() {
    if (!available()) return 0;
    return percentOnScale(peakAmps.exchange(0.0f));
}

void endStroke(uint64_t owner, bool (*validator)(uint64_t)) {
    if (stepper == nullptr) return;
    const uint32_t start = millis();
    // The lead limit leaves the pulses alone meanwhile.
    driveGuard::setBraking(true);
    force_limit::endStroke(*stepper,
        static_cast<uint32_t>(Config::Driver::maxAcceleration * (1_mm)), owner, validator, [&] {
            vTaskDelay(1);
            return millis() - start < 400 && (validator == nullptr || validator(owner));
        });
    driveGuard::setBraking(false);
}

int loadPercent() {
    if (!available()) return 0;
    return percentOnScale(gaugeAmps.load());
}

void rest() {
    playing = false;
#if OSSM_HAT_SERIAL_BACKEND
    if (capArmed.load()) capResting = true;
#endif
}

bool beginFixedCap() {
#if OSSM_HAT_SERIAL_BACKEND
    if (!available() || getOssmHatBusMode() != OssmHatBusMode::StepDir) return false;
    capFixed = 0;
    // A play mode's rest may still be handing the cap back: arm afresh.
    capResting = false;
    capArmed = false;
    armCap();
    return capArmed.load() && capOriginal.load() != 0;
#else
    return false;
#endif
}

void setFixedCap(uint16_t registerValue) {
#if OSSM_HAT_SERIAL_BACKEND
    const uint16_t original = capOriginal.load();
    if (registerValue < drive_cap::minimumRegister) registerValue = drive_cap::minimumRegister;
    if (original != 0 && registerValue > original) registerValue = original;
    // Units digit is the stall alarm time: always 0.
    registerValue -= registerValue % 10;
    capFixed = registerValue;
#else
    (void)registerValue;
#endif
}

void endFixedCap() {
#if OSSM_HAT_SERIAL_BACKEND
    capFixed = 0;
    if (capArmed.load()) capResting = true;
#endif
}

uint16_t ownCapRegister() {
#if OSSM_HAT_SERIAL_BACKEND
    return capOriginal.load();
#else
    return 0;
#endif
}

uint16_t knownCapRegister() {
#if OSSM_HAT_SERIAL_BACKEND
    return getOssmHatOutputCap().known;
#else
    return 0;
#endif
}

void restart() {
    playing = true;
#if OSSM_HAT_SERIAL_BACKEND
    capFixed = 0;
    armCap();
    // A play mode starts: whatever the constant-pressure hold left (its
    // least cap after a Stop) goes. The cap then comes up only once a reading
    // shows that the carriage is free (drive_cap::Controller).
    pressureReference = NAN;
#endif
    restartPending = true;
    yieldAtMs = 0;
    scale = 1.0f;
}

void setPressureCapPercent(float referencePercent) {
#if OSSM_HAT_SERIAL_BACKEND
    pressureReference = std::isfinite(referencePercent) && referencePercent > 0 ? referencePercent : NAN;
#else
    (void)referencePercent;
#endif
}

void endPressureCap(float referencePercent) {
#if OSSM_HAT_SERIAL_BACKEND
    if (std::isfinite(pressureReference.load())) setPressureCapPercent(referencePercent);
#else
    (void)referencePercent;
#endif
}

uint16_t pressureCapRegister() {
#if OSSM_HAT_SERIAL_BACKEND
    return std::isfinite(pressureReference.load()) ? pressureRegister.load() : 0;
#else
    return 0;
#endif
}

bool pressureCapInForce() {
#if OSSM_HAT_SERIAL_BACKEND
    const uint16_t wanted = pressureCapRegister();
    if (!capArmed.load() || wanted == 0) return false;
    const OssmHatOutputCap bus = getOssmHatOutputCap();
    return bus.possible && !bus.unreliable && bus.known == wanted;
#else
    return false;
#endif
}

bool armPressureCap() {
#if OSSM_HAT_SERIAL_BACKEND
    available();
    armCap();
    return capArmed.load();
#else
    return false;
#endif
}

void rewritePressureCap() {
#if OSSM_HAT_SERIAL_BACKEND
    if (std::isfinite(pressureReference.load()) && pressureRegister.load() != 0) requestOssmHatOutputCapRewrite();
#endif
}

Status status() {
    Status out;
    out.available = available();
    out.percent = force_limit::clampPercent(settings.force);
    float ceiling = ceilingNow();
#if OSSM_HAT_SERIAL_BACKEND
    // While the servo's cap is in control, the ceiling is what a carriage
    // held at that cap draws.
    const uint16_t original = capOriginal.load();
    const float share = limitShareNow();
    if (inMotor.load() && original != 0 && std::isfinite(share)) {
        ceiling = drive_cap::heldAmps(
            capModel(), drive_cap::settingPercent(capModel(), share, original / 10.0f, supplyVoltsNow.load(),
                                                  floorPercentNow.load()));
    }
#endif
    out.ceilingAmps = std::isfinite(ceiling) ? ceiling : 0;
    out.amps = lastAmps.load();
    out.speedScale = speedScale();
    portENTER_CRITICAL(&mux);
    out.yields = limiter.trips();
    out.stale = limiter.stale();
    portEXIT_CRITICAL(&mux);
    out.inMotor = inMotor.load();
    out.pressing = pressingNow.load();
    out.lagMm = lagNow.load();
    out.holds = holdCount.load();
#if OSSM_HAT_SERIAL_BACKEND
    const OssmHatOutputCap bus = getOssmHatOutputCap();
    out.capPercent = bus.known / 10.0f;
    out.ownCapPercent = capOriginal.load() / 10.0f;
    {
        const float floor = floorPercentNow.load();
        out.floorPercent = out.inMotor && std::isfinite(floor) ? floor : 0.0f;
    }
    out.capWrites = bus.writes;
    out.capFailures = bus.failures;
#endif
    out.guardPercent = guardPercentNow.load();
    out.source = source();
    {
        portENTER_CRITICAL(&estimateMux);
        out.pushNewtons = lastReading.estimate.pushNewtons;
        portEXIT_CRITICAL(&estimateMux);
    }
    return out;
}

void setLagScale(float scale) {
    lagScaleNow = std::isfinite(scale) && scale > 1 ? scale : 1.0f;
}

void setGuardPercent(int percent) {
    guardPercentNow = percent < 0 ? 0 : percent > 100 ? 100 : percent;
}

int guardPercent() { return guardPercentNow.load(); }

void setLoopGainShares(float position, float speed) {
    positionShareNow = force_estimate::clampShare(position);
    speedShareNow = force_estimate::clampShare(speed);
}

force_estimate::Source source() { return static_cast<force_estimate::Source>(sourceNow.load()); }

void setSource(force_estimate::Source source) { sourceNow = static_cast<uint8_t>(source); }

force_estimate::Constants constants() {
    portENTER_CRITICAL(&estimateMux);
    const force_estimate::Constants out = estimateConstants;
    portEXIT_CRITICAL(&estimateMux);
    return out;
}

void setConstants(const force_estimate::Constants &constants) {
    portENTER_CRITICAL(&estimateMux);
    estimateConstants = constants;
    portEXIT_CRITICAL(&estimateMux);
}

ForceReading forceReading() {
    if (!available()) return ForceReading{};
    portENTER_CRITICAL(&estimateMux);
    ForceReading out = lastReading;
    portEXIT_CRITICAL(&estimateMux);
    out.source = source();
    out.percent = percentOnScale(out.loadAmps);
    return out;
}

namespace {

uint32_t streamIntervalMs = 0;  // 0 = not streaming
uint32_t streamedSequence = 0;
uint32_t streamedAtMs = 0;

const char *flag(bool value) { return value ? "true" : "false"; }

// JSON has no NaN: a missing fit prints null.
void printNumber(const char *name, float value, const char *after = ",") {
    if (std::isfinite(value)) Serial.printf("\"%s\":%.4g%s", name, value, after);
    else Serial.printf("\"%s\":null%s", name, after);
}

void announceConstants(const force_estimate::Constants &c) {
    Serial.printf("\"constants\":{\"ke\":%.5g,\"r\":%.4g,\"npa\":%.4g,\"fe\":%.4g,\"friction\":%.4g,"
                  "\"drag\":%.4g,\"mass\":%.4g,\"feFull\":%.4g,\"feNone\":%.4g,\"feAge\":%lu,"
                  "\"lag\":%.4g,\"maxA\":%.4g}",
                  c.keVoltsPerRpm, c.ohms, c.newtonsPerAmp, c.feNewtonsPerMm, c.frictionNewtons,
                  c.dragNewtonsPerMS, c.massKg, c.feFullBelowMmS, c.feNoneAboveMmS,
                  static_cast<unsigned long>(c.feMaxAgeMs), c.stockLagSeconds, c.maxWindingAmps);
}

void announce() {
    const ForceReading r = forceReading();
    const auto &e = r.estimate;
    Serial.printf("RAD_FORCE {\"available\":%s,\"source\":\"%s\",\"seq\":%lu,\"ageMs\":%lu,", flag(r.available),
                  force_estimate::sourceName(r.source), static_cast<unsigned long>(r.sequence),
                  static_cast<unsigned long>(r.available ? millis() - r.atMs : 0));
    Serial.printf("\"duty\":%.2f,\"dutyOffset\":%.2f,\"offsetLearned\":%s,\"volts\":%.2f,\"rpm\":%.1f,"
                  "\"supplyA\":%.3f,\"accel\":%.0f,",
                  r.dutyPercent, r.dutyOffsetPercent, flag(r.dutyOffsetLearned), r.volts, r.speedRpm, r.supplyAmps,
                  r.accelMmS2);
    Serial.printf("\"fe\":{\"known\":%s,\"counts\":%ld,\"ageMs\":%lu,\"wanted\":%s,\"catchingUp\":%s},",
                  flag(r.followingErrorKnown), static_cast<long>(r.followingErrorCounts),
                  static_cast<unsigned long>(r.followingErrorKnown ? r.followingErrorAgeMs : 0),
                  flag(r.followingErrorWanted), flag(r.catchingUp));
    Serial.printf("\"gains\":[%.3f,%.3f],", r.positionShare, r.speedShare);
    Serial.printf("\"estimate\":{\"valid\":%s,\"clipped\":%s,\"fromBalance\":%s,\"speedMmS\":%.1f,\"windingA\":%.3f,"
                  "\"currentN\":%.2f,\"freeN\":%.2f,\"feMm\":%.3f,\"feN\":%.2f,\"feWeight\":%.2f,"
                  "\"pushN\":%.2f,\"heldA\":%.3f,",
                  flag(e.valid), flag(e.clipped), flag(e.fromBalance), e.speedMmS, e.windingAmps, e.currentNewtons, e.freeNewtons,
                  e.feMm, e.feNewtons, e.feWeight, e.pushNewtons, e.heldAmps);
    printNumber("balanceA", e.balanceAmps);
    printNumber("balanceN", e.balanceNewtons, "},");
    Serial.printf("\"supplyLoadA\":%.3f,\"loadA\":%.3f,\"percent\":%d,", r.supplyLoadAmps, r.loadAmps,
                  r.percent);
    printNumber("fitR", r.fitOhms);
    printNumber("fitKe", r.fitKe);
    announceConstants(constants());
    Serial.print("}\n");
}

void streamLine(const ForceReading &r) {
    const auto &e = r.estimate;
    // One line per reading; columns in docs/force-reading.md.
    Serial.printf("FORCE,%lu,%lu,%s,%.2f,%.2f,%.1f,%.3f,%.0f,%d,%ld,%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.3f,%.2f,"
                  "%.2f,%.2f,%.3f,%.3f,%d,%.2f,%d,%.3f,%d\n",
                  static_cast<unsigned long>(r.atMs), static_cast<unsigned long>(r.sequence),
                  force_estimate::sourceName(r.source), r.dutyPercent, r.volts, r.speedRpm, r.supplyAmps,
                  r.accelMmS2, r.followingErrorKnown ? 1 : 0, static_cast<long>(r.followingErrorCounts),
                  static_cast<unsigned long>(r.followingErrorKnown ? r.followingErrorAgeMs : 0),
                  r.positionShare, r.speedShare, e.windingAmps, e.currentNewtons, e.freeNewtons, e.feMm,
                  e.feNewtons, e.feWeight, e.pushNewtons, e.heldAmps, r.supplyLoadAmps, r.percent,
                  r.dutyOffsetPercent, r.catchingUp ? 1 : 0,
                  std::isfinite(e.balanceAmps) ? e.balanceAmps : 0.0f, e.fromBalance ? 1 : 0);
}

#if defined(VERSIONDEV)
// `force <name> <value>`: one constant, RAM only.
bool setConstant(const char *name, float value) {
    if (!std::isfinite(value)) return false;
    force_estimate::Constants c = constants();
    if (strcmp(name, "ke") == 0 && value >= 0) c.keVoltsPerRpm = value;
    else if (strcmp(name, "r") == 0 && value > 0) c.ohms = value;
    else if (strcmp(name, "trust") == 0 && value >= 0) c.balanceTrustDutyPercent = value;
    else if (strcmp(name, "moving") == 0 && value >= 0) c.balanceMovingRpm = value;
    else if (strcmp(name, "npa") == 0 && value > 0) c.newtonsPerAmp = value;
    else if (strcmp(name, "fe") == 0 && value >= 0) c.feNewtonsPerMm = value;
    else if (strcmp(name, "friction") == 0 && value >= 0) c.frictionNewtons = value;
    else if (strcmp(name, "drag") == 0 && value >= 0) c.dragNewtonsPerMS = value;
    else if (strcmp(name, "mass") == 0 && value >= 0) c.massKg = value;
    else if (strcmp(name, "fefull") == 0 && value >= 0) c.feFullBelowMmS = value;
    else if (strcmp(name, "fenone") == 0 && value >= 0) c.feNoneAboveMmS = value;
    else if (strcmp(name, "feage") == 0 && value >= 0) c.feMaxAgeMs = static_cast<uint32_t>(value);
    else if (strcmp(name, "lag") == 0 && value >= 0) c.stockLagSeconds = value;
    else if (strcmp(name, "catchup") == 0 && value >= 0) c.feCatchUpMmS2 = value;
    else if (strcmp(name, "catchuphold") == 0 && value >= 0) c.feCatchUpHoldMs = static_cast<uint32_t>(value);
    else if (strcmp(name, "acclag") == 0 && value >= 0) c.accelLagSeconds2 = value;
    else return false;
    setConstants(c);
    return true;
}
#endif

}  // namespace

bool consoleCommand(const char *command) {
    if (strncmp(command, "force", 5) != 0 || (command[5] != '\0' && command[5] != ' ')) return false;
    const char *rest = command + 5;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned hz = 0;
    if (sscanf(rest, "stream %u", &hz) == 1) {
        streamIntervalMs = hz == 0 ? 0 : 1000 / (hz > 50 ? 50 : hz);
        streamedSequence = 0;
        Serial.printf("FORCE_STREAM %u\n", hz > 50 ? 50 : hz);
        return true;
    }
#if defined(VERSIONDEV)
    if (strcmp(rest, "blend") == 0 || strcmp(rest, "supply") == 0) {
        setSource(rest[0] == 'b' ? force_estimate::Source::Blend : force_estimate::Source::Supply);
        announce();
        return true;
    }
    if (strcmp(rest, "defaults") == 0) {
        setConstants(force_estimate::Constants{});
        announce();
        return true;
    }
    char name[12] = {};
    float value = NAN;
    if (sscanf(rest, "%11s %f", name, &value) == 2 && setConstant(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_FORCE_ERROR unknown");
    return true;
}

bool consoleBusy() { return streamIntervalMs != 0; }

void consolePoll() {
    if (streamIntervalMs == 0) return;
    const uint32_t now = millis();
    if (now - streamedAtMs < streamIntervalMs) return;
    const ForceReading r = forceReading();
    if (!r.available || r.sequence == streamedSequence) return;
    streamedSequence = r.sequence;
    streamedAtMs = now;
    streamLine(r);
}

}  // namespace forceLimit
