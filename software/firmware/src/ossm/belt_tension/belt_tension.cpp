#include "belt_tension.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <new>
#include <nvs.h>

#include "belt_tension_logic.h"
#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace belt_tension_test {
namespace {

using belt_tension::Slip;
using belt_tension::Tuning;

constexpr const char *tag = "BeltTension";
const Tuning tuning;

// Speeds and ramps, in mm/s and mm/s^2.
constexpr float travelMmS = 20.0f;
constexpr float searchMmS = 5.0f;
constexpr float pushMmS = 10.0f;
constexpr float accelMmS2 = 200.0f;
// The carriage counts as free (following the command) within this lag.
constexpr float freeLagMm = 0.35f;
// The motor's encoder: counts per millimetre of belt.
constexpr double countsPerMm = Config::Hat::countsPerPulse * Config::Driver::stepsPerMM;
// Tension the advice aims for: the belt holds the servo's whole output.
constexpr int targetTension = 100;

std::atomic<uint32_t> presses{0};
std::atomic<uint32_t> screenClaim{0};

// ---------------------------------------------------------------- storage

// Tension points per screw turn this machine showed before, x100 in NVS.
constexpr const char *nvsNamespace = "beltTension";
constexpr const char *nvsSlopeKey = "slope100";

float loadSlope() {
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READONLY, &handle) != ESP_OK) return NAN;
    int32_t value = 0;
    const bool found = nvs_get_i32(handle, nvsSlopeKey, &value) == ESP_OK;
    nvs_close(handle);
    return found && value > 0 ? value / 100.0f : NAN;
}

void storeSlope(float slope) {
    if (!std::isfinite(slope) || slope <= 0) return;
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
    nvs_set_i32(handle, nvsSlopeKey, static_cast<int32_t>(lroundf(slope * 100.0f)));
    nvs_commit(handle);
    nvs_close(handle);
}

// ---------------------------------------------------------------- screen

struct Screen {
    char title[24] = "";
    char lines[4][32] = {};
    char footerLeft[16] = "";
    char footerRight[16] = "";
};

// Frames show() could not draw, by cause, for the result record.
std::atomic<uint32_t> skippedBusy{0};      // display mutex not free within 20 ms
std::atomic<uint32_t> skippedNotOwner{0};  // another page claimed the screen

void drawUpper(u8g2_t *u8g2, int x, int y, const char *text) {
    char upper[32];
    int i = 0;
    for (; text[i] != '\0' && i < static_cast<int>(sizeof(upper)) - 1; ++i)
        upper[i] = static_cast<char>(toupper(static_cast<unsigned char>(text[i])));
    upper[i] = '\0';
    u8g2_DrawStr(u8g2, x, y, upper);
}

// The whole page in one pass: clear once, then draw. ui::setHeader and
// ui::setFooter clear their strip with u8g2_ClearBuffer, which ignores the
// clip window and wipes the whole picture, so a footer drawn last left the
// page blank but for the footer (bench, 2026-12-13).
void show(const Screen &screen) {
    const uint32_t claim = screenClaim.load();
    if (displayMutex == nullptr || xSemaphoreTake(displayMutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        skippedBusy.fetch_add(1);
        return;
    }
    if (ownsScreen(claim)) {
        u8g2_t *u8g2 = display.getU8g2();
        u8g2_SetMaxClipWindow(u8g2);
        u8g2_ClearBuffer(u8g2);
        u8g2_SetFont(u8g2, ui::Font::header);
        drawUpper(u8g2, 0, ui::HEADER_HEIGHT, screen.title);
        u8g2_SetFont(u8g2, ui::Font::small);
        for (int line = 0; line < 4; ++line)
            u8g2_DrawStr(u8g2, 0, ui::PAGE_TOP + 11 + line * 10, screen.lines[line]);
        u8g2_SetFont(u8g2, ui::Font::header);
        drawUpper(u8g2, 0, ui::SCREEN_HEIGHT, screen.footerLeft);
        if (screen.footerRight[0] != '\0') {
            char upper[16];
            int i = 0;
            for (; screen.footerRight[i] != '\0' && i < 15; ++i)
                upper[i] = static_cast<char>(toupper(static_cast<unsigned char>(screen.footerRight[i])));
            upper[i] = '\0';
            u8g2_DrawStr(u8g2, ui::SCREEN_WIDTH - u8g2_GetStrWidth(u8g2, upper), ui::SCREEN_HEIGHT, upper);
        }
        flushDisplay();
    } else {
        skippedNotOwner.fetch_add(1);
    }
    xSemaphoreGive(displayMutex);
}

Screen screenOf(const char *title, const char *a, const char *b = "", const char *c = "",
                const char *d = "", const char *left = "Hold: exit", const char *right = "") {
    Screen screen;
    snprintf(screen.title, sizeof(screen.title), "%s", title);
    snprintf(screen.lines[0], sizeof(screen.lines[0]), "%s", a);
    snprintf(screen.lines[1], sizeof(screen.lines[1]), "%s", b);
    snprintf(screen.lines[2], sizeof(screen.lines[2]), "%s", c);
    snprintf(screen.lines[3], sizeof(screen.lines[3]), "%s", d);
    snprintf(screen.footerLeft, sizeof(screen.footerLeft), "%s", left);
    snprintf(screen.footerRight, sizeof(screen.footerRight), "%s", right);
    return screen;
}

// ---------------------------------------------------------------- the run

class Run {
  public:
    explicit Run(uint64_t revision) : revision_(revision) {}

    bool current() const {
        return motorSafetyEventCurrent(revision_) && stateMachine->is("beltTension.idle"_s);
    }

    // Waits for a short press. False when the test was left.
    bool waitPress(uint32_t since) {
        ScreenPacer pacer;
        while (current()) {
            if (presses.load() != since) return true;
            pacer.wait();
        }
        return false;
    }

    // Shows `screen` and waits for a press while the knob sets a number of
    // eighths of a turn (shown on line 3). False when the test was left.
    bool askTurns(Screen screen, int &eighths) {
        // One knob click per eighth of a turn, up to two turns either way.
        encoder.setBoundaries(-16, 16, false);
        encoder.setAcceleration(0);
        encoder.setEncoderValue(eighths);
        const uint32_t since = presses.load();
        int shown = INT32_MIN;
        ScreenPacer pacer;
        while (current()) {
            const int now = static_cast<int>(encoder.readEncoder());
            if (now != shown) {
                shown = now;
                char turns[40];
                belt_tension::formatTurns(now, turns, sizeof(turns));
                snprintf(screen.lines[3], sizeof(screen.lines[3]), "Turned: %.20s", turns);
                show(screen);
            }
            if (presses.load() != since) {
                eighths = shown;
                return true;
            }
            pacer.wait();
        }
        return false;
    }

    // Everything the test needs before it moves. A message for the user
    // when something is missing.
    const char *prepare() {
        if (stepper == nullptr) return "No motor";
#if OSSM_HAT_SERIAL_BACKEND
        if (!forceLimit::available()) return "No OSSM HAT";
        if (getOssmHatBusMode() != OssmHatBusMode::StepDir) return "HAT not bus master";
        if (getMotorSafetyStatus().required) return "Serial guard active";
        if (!forceLimit::beginFixedCap()) return "Force not readable";
        own_ = belt_tension::ownPercent(forceLimit::ownCapRegister());
        if (belt_tension::forceCapPercent(tuning.startPercent, own_, tuning) <= tuning.contactPercent + 1)
            return "Servo force too low";
        if (!motorSafetyBeginNormalOperation(revision_)) return motorSafetyReason();
        stepperTranslateFrame(StepperFrame::Native);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        if (!enableMotorOutputs()) return motorSafetyReason();
        // Homing left the rear stop homingOffset past native 0.
        stopSteps_ = static_cast<int32_t>(Config::Driver::homingOffsetMn);
        return nullptr;
#else
        return "Needs classic ESP32";
#endif
    }

    struct Result {
        const char *error = nullptr;
        bool slipped = false;
        Slip slip = Slip::None;
        int firstPercent = 0;  // the force level this attempt started at
        int slipPercent = 0;
        int heldPercent = 0;   // 0: held none of this attempt's levels
        float heldAmps = 0;
        float volts = 0;
    };

    // One attempt: find the stop, then press it at rising force from
    // `resumePercent` (0 = from the start) until the belt skips or the
    // servo's own cap held.
    Result attempt(int attemptNumber, int resumePercent) {
        Result result;
        attempt_ = attemptNumber;
        contactMm_ = NAN;
        level_ = 0;
        levelIndex_ = 0;
        levelCount_ = 0;
        lastDepth_ = NAN;
        phase("Setting force");
        if (!setCap(tuning.contactPercent)) return fail(result, "Force write failed");
        phase("Moving to stop");
        // Free, short of the stop.
        if (!moveTo(stopSteps_ - mmToSteps(tuning.approachGapMm), travelMmS)) return fail(result, lastError_);
        if (!settle(150)) return fail(result, lastError_);
        phase("Learning direction");
        if (!learnPolarity()) return fail(result, lastError_);
        float contactMm = NAN;
        phase("Finding stop");
        if (!touch(tuning.searchMm, contactMm)) return fail(result, lastError_);
        contactMm_ = contactMm;
        Serial.printf("BELT_TENSION contact attempt=%d contactMm=%.2f stopSteps=%ld ownCap=%d polarity=%d\n",
                      attempt_, contactMm, static_cast<long>(stopSteps_), own_, polarity_);
        float previousDepth = NAN;
        int level = belt_tension::firstLevel(resumePercent, tuning);
        result.firstPercent = level;
        for (int l = level; l != 0; l = belt_tension::nextLevel(l, tuning)) ++levelCount_;
        result.heldPercent = 0;
        while (level != 0) {
            level_ = level;
            ++levelIndex_;
            lastDepth_ = previousDepth;
            phase("Setting force");
            const int levelCap = belt_tension::forceCapPercent(level, own_, tuning);
            if (!setCap(levelCap)) return fail(result, "Force write failed");
            phase("Pressing");
            float depth = NAN, peakAmps = 0, volts = 0;
            const bool runaway = !press(contactMm, depth, peakAmps, volts);
            if (!current()) return fail(result, "Stopped");
            if (lastError_ != nullptr && !runaway) return fail(result, lastError_);
            // Back off, drop to the contact cap, and touch the stop again.
            phase("Backing off");
            if (!moveTo(stopSteps_ - mmToSteps(tuning.approachGapMm), pushMmS) || !waitFree(1500))
                return fail(result, lastError_ ? lastError_ : "Carriage stuck");
            if (!setCap(tuning.contactPercent)) return fail(result, "Force write failed");
            float again = NAN;
            phase("Checking for slip");
            if (!touch(tuning.approachGapMm + tuning.runawayMm, again)) return fail(result, lastError_);
            const float shift = again - contactMm;
            const Slip slip = belt_tension::judge(depth, previousDepth, shift, tuning);
            Serial.printf("BELT_TENSION level attempt=%d force=%d regCap=%d depthMm=%.2f shiftMm=%.2f "
                          "peakA=%.2f volts=%.1f slip=%s\n",
                          attempt_, level, levelCap, depth, shift, peakAmps, volts,
                          belt_tension::slipName(slip));
            if (slip != Slip::None) {
                result.slipped = true;
                result.slip = slip;
                result.slipPercent = level;
                result.heldPercent = belt_tension::heldBelow(level, result.firstPercent, tuning);
                result.volts = volts;
                // The stop, in step counts, is where it was touched last.
                return result;
            }
            contactMm = again;
            contactMm_ = again;
            previousDepth = depth;
            result.heldPercent = level;
            result.heldAmps = peakAmps;
            result.volts = volts;
            level = belt_tension::nextLevel(level, tuning);
        }
        return result;
    }

    // Leave the carriage free and hand the cap back.
    void finish() {
        if (current() && stepper != nullptr) {
            moveTo(stopSteps_ - mmToSteps(tuning.approachGapMm + 5.0f), travelMmS);
        }
        forceLimit::endFixedCap();
    }

    int own() const { return own_; }
    const char *lastError() const { return lastError_; }

  private:
    struct Sample {
        int32_t counts = 0;
        float amps = 0;
        float volts = 0;
        uint32_t sequence = 0;
    };

    Result &fail(Result &result, const char *message) {
        result.error = message ? message : "Failed";
        return result;
    }

    static int32_t mmToSteps(float mm) { return static_cast<int32_t>(lroundf(mm * Config::Driver::stepsPerMM)); }

    bool read(Sample &out) {
        OssmHatTelemetry telemetry;
        if (!readOssmHatTelemetry(telemetry) ||
            static_cast<uint32_t>(millis() - telemetry.updatedAtMs) > 100) {
            lastError_ = "HAT feedback lost";
            return false;
        }
        out.counts = telemetry.positionCounts;
        out.amps = telemetry.currentAmps;
        out.volts = telemetry.voltageVolts;
        out.sequence = telemetry.sequence;
        live(out);
        return true;
    }

    // Where the motor is along the push (towards the rear stop), in mm from
    // the reference, and where the command is.
    float measuredMm(const Sample &sample) const {
        return static_cast<float>(polarity_ * (sample.counts - refCounts_) / countsPerMm);
    }
    float commandedMm() const {
        return static_cast<float>(stepper->getCurrentPosition() - refSteps_) / Config::Driver::stepsPerMM;
    }

    bool usable() {
        if (!current()) {
            lastError_ = "Stopped";
            return false;
        }
        if (!motorSafetyCanEnableOutputs()) {
            lastError_ = motorSafetyReason();
            return false;
        }
        return true;
    }

    bool startMove(int32_t target, float speedMmS) {
        if (!usable()) return false;
        stepper->setAcceleration(static_cast<int32_t>(accelMmS2 * Config::Driver::stepsPerMM));
        stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * Config::Driver::stepsPerMM));
        if (stepper->moveToForOwner(target, revision_, motorSafetyEventCurrent, false) != 0) {
            lastError_ = "Move refused";
            return false;
        }
        return true;
    }

    bool moveTo(int32_t target, float speedMmS) {
        lastError_ = nullptr;
        if (!startMove(target, speedMmS)) return false;
        while (stepper->isRunning()) {
            Sample sample;
            if (!usable() || !read(sample)) {
                stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        return usable();
    }

    bool settle(uint32_t ms) {
        const uint32_t start = millis();
        while (millis() - start < ms) {
            if (!usable()) return false;
            // Keeps the live screen going; a missed reading is not an error here.
            const char *error = lastError_;
            Sample sample;
            read(sample);
            lastError_ = error;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        return true;
    }

    // Waits until the motor follows the command again (the carriage is free
    // of the stop). False after `timeoutMs`.
    bool waitFree(uint32_t timeoutMs) {
        const uint32_t start = millis();
        while (millis() - start < timeoutMs) {
            Sample sample;
            if (!usable() || !read(sample)) return false;
            if (std::fabs(commandedMm() - measuredMm(sample)) <= freeLagMm) return true;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        lastError_ = "Carriage not free";
        return false;
    }

    // The encoder's direction against the step counter, from one free move
    // of a few millimetres. Native pulses count the encoder up on the Test
    // Rig's servo (Config::Hat::countsPerPulse); a machine wired the other
    // way is caught here instead of being pressed the wrong way.
    bool learnPolarity() {
        if (polarityKnown_) return resetReference();
        Sample before;
        if (!read(before)) return false;
        const int32_t fromSteps = stepper->getCurrentPosition();
        const int32_t back = fromSteps - mmToSteps(5.0f);
        if (!moveTo(back, travelMmS) || !settle(150)) return false;
        Sample after;
        if (!read(after)) return false;
        const double steps = static_cast<double>(stepper->getCurrentPosition() - fromSteps);
        const double counts = static_cast<double>(after.counts - before.counts);
        const double ratio = counts / (steps * Config::Hat::countsPerPulse);
        Serial.printf("BELT_TENSION polarity steps=%.0f counts=%.0f ratio=%.2f\n", steps, counts, ratio);
        if (std::fabs(std::fabs(ratio) - 1.0) > 0.3) {
            lastError_ = "Encoder scale wrong";
            return false;
        }
        polarity_ = ratio > 0 ? 1 : -1;
        polarityKnown_ = true;
        if (!moveTo(fromSteps, travelMmS) || !settle(150)) return false;
        return resetReference();
    }

    // The reference for measuredMm/commandedMm: here, at rest and free.
    bool resetReference() {
        // Called right after a move: let the motor catch up first.
        if (!settle(150)) return false;
        Sample sample;
        if (!read(sample)) return false;
        refSteps_ = stepper->getCurrentPosition();
        refCounts_ = sample.counts;
        return true;
    }

    // Creep towards the stop at the contact cap until the motor lags the
    // command: the carriage is on the stop. `contactMm` is where the motor
    // settled there. Moves the stop's step position to match, then backs
    // off to the approach gap. `beyondMm`: how far past the stop as last
    // known to look.
    bool touch(float beyondMm, float &contactMm) {
        lastError_ = nullptr;
        const int32_t limit = stopSteps_ + mmToSteps(beyondMm);
        if (!startMove(limit, searchMmS)) return false;
        bool contact = false;
        uint32_t lastSequence = 0;
        while (stepper->isRunning()) {
            Sample sample;
            if (!usable() || !read(sample)) {
                stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                return false;
            }
            if (sample.sequence != lastSequence) {
                lastSequence = sample.sequence;
                if (commandedMm() - measuredMm(sample) >= tuning.contactLagMm) {
                    contact = true;
                    stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        while (stepper->isRunning()) vTaskDelay(pdMS_TO_TICKS(5));
        if (!contact) {
            lastError_ = "Rear stop not found";
            return false;
        }
        // Pressing at the contact cap now; let it settle, then read.
        if (!settle(250)) return false;
        Sample sample;
        if (!read(sample)) return false;
        contactMm = measuredMm(sample);
        stopSteps_ = refSteps_ + mmToSteps(contactMm);
        return moveTo(stopSteps_ - mmToSteps(tuning.approachGapMm), pushMmS) && waitFree(1500);
    }

    // Press the stop at the cap that is set: command pushMm past the
    // contact, hold, and record the deepest the motor got. False on a
    // runaway (stopped at once) or a lost reading (lastError_).
    bool press(float contactMm, float &depth, float &peakAmps, float &volts) {
        lastError_ = nullptr;
        depth = -INFINITY;
        peakAmps = 0;
        const int32_t target = refSteps_ + mmToSteps(contactMm + tuning.pushMm);
        if (!startMove(target, pushMmS)) return false;
        uint32_t arrivedAt = 0;
        for (;;) {
            Sample sample;
            if (!usable() || !read(sample)) {
                stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                return true;
            }
            const float d = measuredMm(sample) - contactMm;
            if (d > depth) depth = d;
            if (sample.amps > peakAmps) peakAmps = sample.amps;
            volts = sample.volts;
            if (d >= tuning.runawayMm) {
                // Stop feeding steps and take the command back behind the
                // carriage straight away.
                stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                return false;
            }
            if (!stepper->isRunning()) {
                if (arrivedAt == 0) arrivedAt = millis() ? millis() : 1;
                if (millis() - arrivedAt >= tuning.holdMs) break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        return true;
    }

    // Ask for the cap and wait until the servo confirms it. Raising it is
    // only ever asked for with the carriage free (after a back-off).
    bool setCap(int percent) {
        const uint16_t value = belt_tension::capRegister(percent);
        forceLimit::setFixedCap(value);
        const uint16_t own = forceLimit::ownCapRegister();
        const uint16_t expected = own != 0 && value > own ? own - own % 10 : value;
        const uint32_t start = millis();
        while (millis() - start < 1500) {
            if (!usable()) return false;
            if (forceLimit::knownCapRegister() == expected) return true;
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        ESP_LOGE(tag, "Output cap %u not confirmed (servo holds %u)", static_cast<unsigned>(expected),
                 static_cast<unsigned>(forceLimit::knownCapRegister()));
        return false;
    }

    // What the test is doing now, for the live screen.
    void phase(const char *name) {
        phase_ = name;
        peakAmps_ = 0;
        drawnAt_ = 0;  // redraw at the next reading
        const char *error = lastError_;
        Sample sample;
        if (stepper != nullptr) read(sample);
        lastError_ = error;
    }

    // The live screen, from each encoder reading, at most ten times a second:
    // attempt, step, cap, phase, current (now and peak in this phase), and
    // how far past the stop the motor is.
    void live(const Sample &sample) {
        if (sample.amps > peakAmps_) peakAmps_ = sample.amps;
        const uint32_t now = millis();
        if (drawnAt_ != 0 && now - drawnAt_ < 100) return;
        drawnAt_ = now ? now : 1;
        Screen screen;
        snprintf(screen.title, sizeof(screen.title), "Belt tension %d", attempt_);
        if (level_ > 0)
            snprintf(screen.lines[0], sizeof(screen.lines[0]), "Step %d/%d force %d%%", levelIndex_,
                     levelCount_, level_);
        else
            snprintf(screen.lines[0], sizeof(screen.lines[0]), "Servo max %d%%", own_);
        snprintf(screen.lines[1], sizeof(screen.lines[1]), "%.20s", phase_);
        snprintf(screen.lines[2], sizeof(screen.lines[2]), "%.2fA  peak %.2fA",
                 static_cast<double>(sample.amps), static_cast<double>(peakAmps_));
        if (std::isfinite(contactMm_) && polarityKnown_) {
            const float depth = measuredMm(sample) - contactMm_;
            if (std::isfinite(lastDepth_))
                snprintf(screen.lines[3], sizeof(screen.lines[3]), "%+.2fmm last %.2f",
                         static_cast<double>(depth), static_cast<double>(lastDepth_));
            else
                snprintf(screen.lines[3], sizeof(screen.lines[3]), "%+.2fmm past stop",
                         static_cast<double>(depth));
        }
        snprintf(screen.footerLeft, sizeof(screen.footerLeft), "Hold: stop");
        show(screen);
    }

    uint64_t revision_;
    int own_ = 0;
    int attempt_ = 0;
    int polarity_ = 1;
    bool polarityKnown_ = false;
    int32_t stopSteps_ = 0;
    int32_t refSteps_ = 0;
    int32_t refCounts_ = 0;
    const char *lastError_ = nullptr;
    // Live screen.
    const char *phase_ = "";
    int level_ = 0;
    int levelIndex_ = 0;
    int levelCount_ = 0;
    float contactMm_ = NAN;
    float lastDepth_ = NAN;
    float peakAmps_ = 0;
    uint32_t drawnAt_ = 0;
};


void showError(Run &run, const char *message) {
    ESP_LOGE(tag, "%s", message);
    Serial.printf("BELT_TENSION error \"%s\"\n", message);
    show(screenOf("Belt tension", "Test stopped:", message, "", "", "Hold: exit", ""));
    run.finish();
}

void testTask(void *parameter) {
    const uint64_t revision = *static_cast<uint64_t *>(parameter);
    delete static_cast<uint64_t *>(parameter);
    Run run(revision);
    showHeaderIcons = false;

    show(screenOf("Belt tension", "Presses the carriage", "on the rear stop at", "rising force until",
                  "the belt slips.", "Hold: exit", "Press: start"));
    if (!run.waitPress(presses.load())) {
        forceLimit::endFixedCap();
        vTaskDelete(nullptr);
        return;
    }
    if (const char *problem = run.prepare()) {
        showError(run, problem);
        vTaskDelete(nullptr);
        return;
    }

    belt_tension::TurnAdvisor advisor;
    float storedSlope = loadSlope();
    int resume = 0;
    int attemptNumber = 0;
    int turnsEighths = 0;  // what the user says they turned before this attempt
    bool slippedEver = false;
    while (run.current()) {
        ++attemptNumber;
        const auto result = run.attempt(attemptNumber, resume);
        if (result.error != nullptr) {
            if (run.current()) showError(run, result.error);
            else forceLimit::endFixedCap();
            break;
        }
        // Tension is the highest force level held. A belt that slipped at the
        // attempt's first level is "below" it; the advice counts that as one
        // step under it.
        const bool below = result.slipped && result.heldPercent == 0;
        const int tension = below ? result.firstPercent - tuning.stepPercent : result.heldPercent;
        advisor.record(turnsEighths / 8.0f, tension);
        const float sessionSlope = advisor.sessionSlope();
        if (std::isfinite(sessionSlope)) {
            storedSlope = belt_tension::blendSlope(storedSlope, sessionSlope);
            storeSlope(storedSlope);
        }
        const float advice = advisor.recommend(tension, targetTension, storedSlope);
        Serial.printf("BELT_TENSION result attempt=%d turnsBefore=%.3f totalTurns=%.3f startForce=%d "
                      "heldForce=%d slipForce=%d slip=%s below=%d ownCap=%d tension=%d heldA=%.2f volts=%.1f "
                      "sessionSlope=%.1f storedSlope=%.1f adviceTurns=%.3f skippedBusy=%u skippedNotOwner=%u\n",
                      attemptNumber, turnsEighths / 8.0f, advisor.totalTurns(), result.firstPercent,
                      result.heldPercent, result.slipPercent, belt_tension::slipName(result.slip),
                      below ? 1 : 0, run.own(), tension, result.heldAmps, result.volts, sessionSlope, storedSlope,
                      advice, static_cast<unsigned>(skippedBusy.load()),
                      static_cast<unsigned>(skippedNotOwner.load()));
        char a[32], b[32], c[32];
        if (result.slipped) {
            slippedEver = true;
            resume = result.slipPercent;
            if (below) snprintf(a, sizeof(a), "Tension <%d%%", result.firstPercent);
            else snprintf(a, sizeof(a), "Tension %d%% slip@%d", tension, result.slipPercent);
            char turns[40];
            belt_tension::formatTurns(static_cast<int>(lroundf(advice * 8.0f)), turns, sizeof(turns));
            snprintf(b, sizeof(b), "Tighten %.12s turn", turns);
            snprintf(c, sizeof(c), "Dial turns you made");
        } else {
            resume = 0;
            snprintf(a, sizeof(a), "Belt held %d%% force", result.heldPercent);
            snprintf(b, sizeof(b), "Tension %d%%: OK", tension);
            snprintf(c, sizeof(c), "Press to run again");
        }
        // Back off before handing over to the user's hands.
        run.finish();
        // The next attempt asks for the force again.
        if (!forceLimit::beginFixedCap()) {
            showError(run, "Force not readable");
            break;
        }
        int eighths = result.slipped ? static_cast<int>(lroundf(advice * 8.0f)) : 0;
        if (!run.askTurns(screenOf("Belt tension", a, b, c, "", "Hold: exit", "Press: retry"), eighths))
            break;
        turnsEighths = eighths;
    }
    // A slipped belt moved the carriage against the motor, so the home no
    // longer describes it; every way out of the test (machine.h) drops the
    // home and the next mode homes first.
    if (slippedEver) Serial.printf("BELT_TENSION note belt slipped this session\n");
    run.finish();
    // Wait here until the long press leaves the state (an error page stays up).
    while (run.current()) vTaskDelay(pdMS_TO_TICKS(50));
    vTaskDelete(nullptr);
}

}  // namespace

void start() {
    screenClaim = claimScreen();
    presses = 0;
    skippedBusy = 0;
    skippedNotOwner = 0;
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (revision == nullptr) return;
    if (!Tasks::startOperation(testTask, "beltTension", 6 * configMINIMAL_STACK_SIZE, nullptr, revision)) {
        delete revision;
    }
}

void press() { presses.fetch_add(1); }

}  // namespace belt_tension_test
