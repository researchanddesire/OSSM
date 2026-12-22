#include "ramp_test.h"

#ifndef OSSM_TUNING_TESTS

namespace ramp_test {
bool offered() { return false; }
void begin() {}
void drawChooser() {}
void choose() {}
void start() {}
void skipStep() {}
}  // namespace ramp_test

#else

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>
#include <nvs.h>

#include "constants/Config.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "ramp_sweep_logic.h"
#include "services/board.h"
#include "services/display.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "structs/SettingPercents.h"
#include "ui.h"
#include "utils/StrokeEngineHelper.h"
#include "utils/analog.h"

namespace sml = boost::sml;
using namespace sml;

namespace ramp_test {
namespace {

constexpr const char *tag = "RampTest";
constexpr float mmPerRevolution = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;
constexpr float keepoutMm = 6.0f;  // as stroke_engine.cpp

// Each step: stop, write the register, start the pattern, let it settle,
// then record.
constexpr uint32_t settleMs = 2000;
constexpr uint32_t recordMs = 6000;
// Planning bound (ramp_sweep::predictedOvershootMm) against the room
// between the stroke and the end stops.
constexpr float overshootShareOfMargin = 0.8f;
// Measured position this far outside the commanded band (share of the
// margin) disarms the motor and ends the run.
constexpr float excursionShareOfMargin = 0.6f;

// NVS: the servo's own value while a run may have changed it.
constexpr const char *nvsNamespace = "rampTest";
constexpr const char *nvsOriginal = "original";
constexpr const char *nvsDirty = "dirty";

constexpr size_t maxSteps = 128;
ramp_sweep::Step plan[maxSteps];

struct Result {
    float maxLag = 0, rmsLag = 0, deepErr = 0, shallowErr = 0;
    bool ran = false, skipped = false;
};
Result results[maxSteps];

std::atomic<int> chosenProgram{0};
std::atomic<bool> skipRequested{false};
uint32_t screenClaim = 0;

bool inState(const char *which) {
    if (std::strcmp(which, "choose") == 0) return stateMachine->is("rampTest.choose"_s);
    return stateMachine->is("rampTest.running"_s);
}

// ---------------------------------------------------------------- NVS ---

void storeOriginal(uint16_t original) {
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
    nvs_set_u16(handle, nvsOriginal, original);
    nvs_set_u8(handle, nvsDirty, 1);
    nvs_commit(handle);
    nvs_close(handle);
}

void clearDirty() {
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
    nvs_set_u8(handle, nvsDirty, 0);
    nvs_commit(handle);
    nvs_close(handle);
}

bool readDirty(uint16_t &original) {
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READONLY, &handle) != ESP_OK) return false;
    uint8_t dirty = 0;
    const bool ok = nvs_get_u8(handle, nvsDirty, &dirty) == ESP_OK && dirty != 0 &&
                    nvs_get_u16(handle, nvsOriginal, &original) == ESP_OK;
    nvs_close(handle);
    return ok && ramp_sweep::valueAllowed(original);
}

// Write `value` and wait for the reader to finish with it.
bool writeRamp(uint16_t value, uint32_t timeoutMs) {
    const uint32_t id = requestOssmHatAccelRamp(value);
    if (id == 0) return false;
    const uint32_t start = millis();
    while (millis() - start < timeoutMs) {
        const OssmHatAccelRamp ramp = getOssmHatAccelRamp();
        if (ramp.completed == id) return ramp.confirmed;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

void bootRestoreTask(void *param) {
    const uint16_t original = static_cast<uint16_t>(reinterpret_cast<uintptr_t>(param));
    // The reader learns the register in its once-a-second full read.
    const uint32_t start = millis();
    while (millis() - start < 30000 && getOssmHatAccelRamp().known == 0)
        vTaskDelay(pdMS_TO_TICKS(250));
    const OssmHatAccelRamp ramp = getOssmHatAccelRamp();
    if (ramp.known == original) {
        clearDirty();
    } else if (ramp.possible && writeRamp(original, 3000)) {
        ESP_LOGW(tag, "Put the servo's own ramp back after a restart: 0x03 %u -> %u",
                 static_cast<unsigned>(ramp.known), static_cast<unsigned>(original));
        clearDirty();
    } else {
        ESP_LOGE(tag, "Could not put the servo's own ramp (0x03 = %u) back; power-cycle the machine",
                 static_cast<unsigned>(original));
    }
    vTaskDelete(nullptr);
}

// -------------------------------------------------------------- screen ---

void drawLines(const char *title, const char *a, const char *b, const char *c,
               const char *d) {
    if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return;
    if (ownsScreen(screenClaim)) {
        u8g2_t *u8g2 = display.getU8g2();
        ui::clearPage(u8g2, true, true);
        u8g2_SetMaxClipWindow(u8g2);
        u8g2_SetFont(u8g2, u8g2_font_helvB08_tf);
        u8g2_DrawStr(u8g2, 0, 10, title);
        u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
        const char *lines[] = {a, b, c, d};
        for (int i = 0; i < 4; ++i)
            if (lines[i]) u8g2_DrawStr(u8g2, 0, 23 + 12 * i, lines[i]);
        flushDisplay();
    }
    xSemaphoreGive(displayMutex);
}

void chooserTask(void *) {
    constexpr int clicksPerRow = 3;
    const int count = static_cast<int>(ramp_sweep::Program::Count);
    encoder.setBoundaries(0, clicksPerRow * count - 1, true);
    encoder.setAcceleration(0);
    encoder.setEncoderValue(chosenProgram.load() * clicksPerRow);
    int shown = -1;
    ScreenPacer pacer;
    while (inState("choose")) {
        const int row = encoder.readEncoder() / clicksPerRow;
        if (row != shown) {
            chosenProgram = row;
            const auto program = static_cast<ramp_sweep::Program>(row);
            const size_t steps = ramp_sweep::buildPlan(program, ramp_sweep::factoryValue, plan, maxSteps);
            char a[32], b[32];
            std::snprintf(a, sizeof(a), "> %s", ramp_sweep::programName(program));
            std::snprintf(b, sizeof(b), "%u steps, ~%u min", static_cast<unsigned>(steps),
                          static_cast<unsigned>((steps * (settleMs + recordMs + 1500) + 59999) / 60000));
            drawLines("Ramp Test: program", a, b, "Turn to pick, press", "Long press: back");
            shown = row;
        }
        pacer.wait();
    }
    vTaskDelete(nullptr);
}

// ----------------------------------------------------------------- run ---

void setPattern(uint8_t pattern) {
    switch (static_cast<StrokePatterns>(pattern)) {
        case StrokePatterns::SimpleStroke: Stroker.setPattern(new SimpleStroke("Simple Stroke"), true); break;
        case StrokePatterns::TeasingPounding: Stroker.setPattern(new TeasingPounding("Teasing Pounding"), true); break;
        case StrokePatterns::RoboStroke: Stroker.setPattern(new RoboStroke("Robo Stroke"), true); break;
        case StrokePatterns::HalfnHalf: Stroker.setPattern(new HalfnHalf("Half'n'Half"), true); break;
        case StrokePatterns::Deeper: Stroker.setPattern(new Deeper("Deeper"), true); break;
        case StrokePatterns::StopNGo: Stroker.setPattern(new StopNGo("Stop'n'Go"), true); break;
        case StrokePatterns::Insist: Stroker.setPattern(new Insist("Insist"), true); break;
    }
}

const char *valueKind(uint16_t value, char *out, size_t size) {
    if (ramp_sweep::ramps(value))
        std::snprintf(out, size, "%u ramp %.0fmm/s2", static_cast<unsigned>(value),
                      ramp_sweep::rampMmPerS2(value, mmPerRevolution));
    else
        std::snprintf(out, size, "%u no ramp FF%d%%", static_cast<unsigned>(value),
                      ramp_sweep::feedForwardPercent(value));
    return out;
}

uint32_t sampleAgeMs() {
    // A telemetry reply is 25 bytes; its reading is that old on arrival.
    const uint32_t baud = getOssmHatStatus().baudRate;
    return baud >= 1200 ? 25U * 10U * 1000U / baud + 1U : 0U;
}

struct Run {
    uint64_t revision = 0;
    bool stillRunning() const {
        return motorSafetyEventCurrent(revision) && inState("running") &&
               motorSafetyCanEnableOutputs();
    }
};

// Stop the pattern and wait for the pulses to end.
void stopAndSettle(const Run &run) {
    Stroker.stopMotionForOwner(run.revision);
    const uint32_t start = millis();
    while (stepper != nullptr && stepper->isRunning() && millis() - start < 3000) vTaskDelay(pdMS_TO_TICKS(5));
    vTaskDelay(pdMS_TO_TICKS(300));  // a lagging carriage arrives
}

void runTask(void *param) {
    Run run;
    run.revision = *static_cast<uint64_t *>(param);
    delete static_cast<uint64_t *>(param);
    char l1[40], l2[40], l3[40], l4[40];

    const OssmHatAccelRamp ramp = getOssmHatAccelRamp();
    if (!ramp.possible || !ramp_sweep::valueAllowed(ramp.known)) {
        drawLines("Ramp Test", "Needs the OSSM HAT as", "the only bus master,", "drive on STEP/DIR.",
                  "Long press: back");
        Serial.printf("RAMP_TEST,refused,possible=%d,known=%u\n", ramp.possible,
                      static_cast<unsigned>(ramp.known));
        while (inState("running")) vTaskDelay(pdMS_TO_TICKS(100));
        vTaskDelete(nullptr);
        return;
    }
    if (!motorSafetyEventCurrent(run.revision) || !motorSafetyBeginNormalOperation(run.revision)) {
        stateMachine->process_event(MotorSafetyFault{run.revision});
        vTaskDelete(nullptr);
        return;
    }
    if (!Stroker.bindMotionOwner(run.revision, motorSafetyEventCurrent)) {
        vTaskDelete(nullptr);
        return;
    }

    const uint16_t original = ramp.known;
    storeOriginal(original);
    const auto program = static_cast<ramp_sweep::Program>(chosenProgram.load());
    const size_t steps = ramp_sweep::buildPlan(program, original, plan, maxSteps);
    for (size_t i = 0; i < steps; ++i) results[i] = Result{};

    // Geometry as the Stroke Engine's: Stroker positions equal the
    // StrokeEngine-frame counter in mm; the end stops are at -keepout and
    // (travel - keepout).
    const float travelMm = std::fabs(calibration.measuredStrokeSteps / Config::Driver::stepsPerMM);
    const float usableMm = travelMm - 2 * keepoutMm;
    const float strokeMm = 0.5f * usableMm;
    const float depthMm = 0.75f * usableMm;
    const float bandMin = depthMm - strokeMm, bandMax = depthMm;
    const float marginMm = std::fmin(bandMin + keepoutMm, (travelMm - keepoutMm) - bandMax);

    machineGeometry geometry = {.physicalTravel = travelMm, .keepoutBoundary = keepoutMm};
    const bool atHome = calibration.justHomed && std::abs(stepper->getCurrentPosition()) < 40;
    calibration.justHomed = false;
    if (atHome) stepperFrame = StepperFrame::StrokeEngine;
    else stepperTranslateFrame(StepperFrame::StrokeEngine);
    Stroker.setStrokeYield(nullptr, nullptr);
    Stroker.begin(&geometry, &servoMotor, stepper);
    Stroker.thisIsHome(5.0f, atHome);
    Stroker.setSensation(0.0f, true);
    Stroker.setDepth(depthMm, true);
    Stroker.setStroke(strokeMm, true);

    Serial.printf("RAMP_TEST,begin,program=%s,steps=%u,original=%u,travel_mm=%.1f,band_mm=%.1f..%.1f,margin_mm=%.1f,baud=%u\n",
                  ramp_sweep::programName(program), static_cast<unsigned>(steps),
                  static_cast<unsigned>(original), travelMm, bandMin, bandMax, marginMm,
                  static_cast<unsigned>(getOssmHatStatus().baudRate));
    Serial.println("RAMP_TEST,columns,step,reg03,ramp_mm_s2,ff_pct,pattern,speed_pct,samples,max_lag_mm,rms_lag_mm,deep_end_err_mm,shallow_end_err_mm,cmd_min_mm,cmd_max_mm,meas_min_mm,meas_max_mm,peak_amps,result");
    Serial.println("RAMP_TRACE,columns,step,t_ms,cmd_mm,meas_mm,lag_mm,amps");

    static ramp_sweep::CommandHistory<256> history;
    ramp_sweep::Recorder recorder;
    uint16_t written = original;
    // The excursion guard starts once the carriage is inside the band: it
    // starts the run from home, outside it.
    bool insideBand = false;
    bool aborted = false;
    const char *abortReason = "";
    size_t done = 0;

    for (size_t i = 0; i < steps && !aborted; ++i) {
        const ramp_sweep::Step &step = plan[i];
        skipRequested = false;
        if (!run.stillRunning()) { aborted = true; abortReason = "left"; break; }

        // Knob: scales the step's speed; at zero the run waits.
        float knob = pollSpeedKnobPercent();
        while (knob < Config::Advanced::commandDeadZonePercentage && run.stillRunning()) {
            drawLines("Ramp Test: paused", "Turn the speed knob up", "to continue.",
                      "Knob scales speeds", "Long press: stop");
            vTaskDelay(pdMS_TO_TICKS(100));
            knob = pollSpeedKnobPercent();
        }
        if (!run.stillRunning()) { aborted = true; abortReason = "left"; break; }
        const float speed = ramp_sweep::scaledSpeed(step.speedPercent, knob);
        const float peakMmS = speed / 100.0f * Config::Driver::maxSpeedMmPerSecond;
        const float predicted = ramp_sweep::predictedOvershootMm(peakMmS, step.value, mmPerRevolution);
        char kind[32];
        valueKind(step.value, kind, sizeof(kind));

        if (predicted > overshootShareOfMargin * marginMm) {
            results[i].skipped = true;
            Serial.printf("RAMP_TEST,%u,%u,,,%s,%.0f,,,,,,,,,,,skipped_predicted_overshoot_%.0fmm\n",
                          static_cast<unsigned>(i + 1), static_cast<unsigned>(step.value),
                          ramp_sweep::patternName(step.pattern), speed, predicted);
            continue;
        }

        stopAndSettle(run);
        if (step.value != written) {
            if (!writeRamp(step.value, 2000)) {
                aborted = true;
                abortReason = "register write failed";
                break;
            }
            written = step.value;
        }
        setPattern(step.pattern);
        Stroker.setSpeed(speed, true);
        if (!Stroker.startPatternForOwner(run.revision)) { aborted = true; abortReason = "start refused"; break; }

        recorder.reset();
        history.reset();
        const uint32_t ageMs = sampleAgeMs();
        uint32_t lastSequence = 0;
        const uint32_t stepStart = millis();
        uint32_t lastDraw = 0;
        bool recording = false;
        bool repeat = false;
        while (millis() - stepStart < settleMs + recordMs) {
            if (!run.stillRunning()) { aborted = true; abortReason = "left"; break; }
            if (skipRequested.exchange(false)) { results[i].skipped = true; break; }
            if (pollSpeedKnobPercent() < Config::Advanced::commandDeadZonePercentage) {
                // Knob to zero: stop now, repeat this step when it comes up.
                stopAndSettle(run);
                repeat = true;
                break;
            }
            const uint32_t now = millis();
            const float commanded = stepper->getCurrentPosition() / Config::Driver::stepsPerMM;
            history.push(now, commanded);
            recording = now - stepStart >= settleMs;

            MotorPositionSample sample;
            if (readMotorPositionSample(sample) && sample.sequence != lastSequence &&
                stepperFrame == StepperFrame::StrokeEngine) {
                lastSequence = sample.sequence;
                float atSample = NAN;
                if (history.lookup(sample.sampledAtMs - ageMs, atSample)) {
                    float amps = NAN;
                    readMotorCurrentAmps(amps);
                    if (sample.positionMm >= bandMin && sample.positionMm <= bandMax) insideBand = true;
                    if (insideBand && ramp_sweep::excursion(sample.positionMm, bandMin, bandMax,
                                              excursionShareOfMargin * marginMm)) {
                        disarmMotorSafety();
                        aborted = true;
                        abortReason = "excursion";
                        Serial.printf("RAMP_TEST,%u,%u,,,%s,%.0f,,,,,,,,,,,ABORT_excursion_meas_%.1fmm\n",
                                      static_cast<unsigned>(i + 1), static_cast<unsigned>(step.value),
                                      ramp_sweep::patternName(step.pattern), speed, sample.positionMm);
                        break;
                    }
                    if (recording) {
                        recorder.add(atSample, sample.positionMm, amps);
                        Serial.printf("RAMP_TRACE,%u,%d,%.2f,%.2f,%.2f,%.2f\n",
                                      static_cast<unsigned>(i + 1),
                                      static_cast<int>(static_cast<int32_t>(
                                          sample.sampledAtMs - ageMs - stepStart - settleMs)),
                                      atSample, sample.positionMm, atSample - sample.positionMm,
                                      std::isfinite(amps) ? amps : 0.0f);
                    }
                }
            }
            if (now - lastDraw >= 250) {
                lastDraw = now;
                std::snprintf(l1, sizeof(l1), "%s", kind);
                std::snprintf(l2, sizeof(l2), "%s %.0f%%", ramp_sweep::patternName(step.pattern), speed);
                std::snprintf(l3, sizeof(l3), "%s lag max %.1f", recording ? "rec" : "settle",
                              recorder.maxLagMm());
                std::snprintf(l4, sizeof(l4), "deep %+.1f shal %+.1f", recorder.deepEndErrorMm(),
                              recorder.shallowEndErrorMm());
                char title[32];
                std::snprintf(title, sizeof(title), "Ramp Test %u/%u", static_cast<unsigned>(i + 1),
                              static_cast<unsigned>(steps));
                drawLines(title, l1, l2, l3, l4);
            }
            vTaskDelay(1);
        }
        if (aborted) break;
        if (repeat) {
            --i;  // unsigned wrap at 0 is undone by the loop's ++i
            continue;
        }
        if (results[i].skipped || recorder.samples() == 0) {
            if (results[i].skipped)
                Serial.printf("RAMP_TEST,%u,%u,,,%s,%.0f,,,,,,,,,,,skipped_by_button\n",
                              static_cast<unsigned>(i + 1), static_cast<unsigned>(step.value),
                              ramp_sweep::patternName(step.pattern), speed);
            continue;
        }
        Result &r = results[i];
        r.ran = true;
        r.maxLag = recorder.maxLagMm();
        r.rmsLag = recorder.rmsLagMm();
        r.deepErr = recorder.deepEndErrorMm();
        r.shallowErr = recorder.shallowEndErrorMm();
        ++done;
        const float rampAccel = ramp_sweep::rampMmPerS2(step.value, mmPerRevolution);
        Serial.printf("RAMP_TEST,%u,%u,%.0f,%d,%s,%.0f,%u,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,ok\n",
                      static_cast<unsigned>(i + 1), static_cast<unsigned>(step.value),
                      std::isfinite(rampAccel) ? rampAccel : 0.0f,
                      ramp_sweep::feedForwardPercent(step.value), ramp_sweep::patternName(step.pattern), speed,
                      static_cast<unsigned>(recorder.samples()), r.maxLag, r.rmsLag, r.deepErr, r.shallowErr,
                      recorder.commandedMinMm(), recorder.commandedMaxMm(), recorder.measuredMinMm(),
                      recorder.measuredMaxMm(), recorder.peakAmps());
    }

    // Stop, then always put the servo's own value back.
    Stroker.stopMotionForOwner(run.revision);
    vTaskDelay(pdMS_TO_TICKS(300));
    bool restored = written == original;
    if (!restored) restored = writeRamp(original, 3000);
    if (restored) clearDirty();
    Serial.printf("RAMP_TEST,end,completed=%u,steps=%u,aborted=%s,restored=%d,reg03=%u\n",
                  static_cast<unsigned>(done), static_cast<unsigned>(steps),
                  aborted ? abortReason : "no", restored, static_cast<unsigned>(original));
    if (!restored) ESP_LOGE(tag, "Could not restore 0x03 = %u; power-cycle the machine", static_cast<unsigned>(original));

    if (!aborted) {
        // Worst step by lag, for the finished screen.
        size_t worst = SIZE_MAX;
        for (size_t i = 0; i < steps; ++i)
            if (results[i].ran && (worst == SIZE_MAX || results[i].maxLag > results[worst].maxLag)) worst = i;
        std::snprintf(l1, sizeof(l1), "%u of %u steps ran", static_cast<unsigned>(done), static_cast<unsigned>(steps));
        if (worst != SIZE_MAX)
            std::snprintf(l2, sizeof(l2), "worst lag %.1fmm #%u", results[worst].maxLag,
                          static_cast<unsigned>(worst + 1));
        else
            std::snprintf(l2, sizeof(l2), "no steps recorded");
        std::snprintf(l3, sizeof(l3), "0x03 back to %u%s", static_cast<unsigned>(original), restored ? "" : " FAILED");
        stateMachine->process_event(Done{});
        drawLines("Ramp Test done", l1, l2, l3, "Log: USB serial");
    } else if (inState("running")) {
        // Still on the run's page: a write failed, the guard tripped, or the
        // motion gate closed.
        std::snprintf(l1, sizeof(l1), "Stopped: %s", abortReason);
        std::snprintf(l2, sizeof(l2), "0x03 back to %u%s", static_cast<unsigned>(original), restored ? "" : " FAILED");
        stateMachine->process_event(Done{});
        drawLines("Ramp Test stopped", l1, l2, "Press: menu", nullptr);
    }
    vTaskDelete(nullptr);
}

}  // namespace

bool offered() { return forceLimit::available(); }

void begin() {
    uint16_t original = 0;
    if (!readDirty(original)) return;
    if (xTaskCreate(bootRestoreTask, "rampRestore", 3072,
                    reinterpret_cast<void *>(static_cast<uintptr_t>(original)), 1, nullptr) != pdPASS)
        ESP_LOGE(tag, "Could not start the ramp restore task");
}

void drawChooser() {
    screenClaim = claimScreen();
    if (xTaskCreate(chooserTask, "rampChooser", 4096, nullptr, 1, nullptr) != pdPASS)
        ESP_LOGE(tag, "Could not start the chooser");
}

void choose() {
    // chosenProgram already follows the encoder.
}

void start() {
    screenClaim = claimScreen();
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (!revision) return;
    if (!Tasks::startOperation(runTask, "rampTestTask", 6144, nullptr, revision,
                               Tasks::operationTaskCore, tskIDLE_PRIORITY + 2))
        delete revision;
}

void skipStep() { skipRequested = true; }

}  // namespace ramp_test

#endif  // OSSM_TUNING_TESTS
