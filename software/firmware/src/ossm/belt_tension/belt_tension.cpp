#include "belt_tension.h"

#include <Arduino.h>
#include <algorithm>
#include <cstring>
#include <atomic>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <new>
#include <nvs.h>

#include "belt_scan_logic.h"
#include "belt_tension_logic.h"
#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "ossm/pages/health.h"
#include "ossm/state/state.h"
#include "services/boardSupply.h"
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

void benchBeltTouching();  // bench only
void benchBeltJudged();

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
// Which test the next start() runs: false = force levels (HAT), true =
// Tension Test Simple (full torque, board current only).
std::atomic<bool> simpleMode{false};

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
    // 0..100: a progress bar in place of line 1 (small font only); -1: none.
    int progress = -1;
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
        {
            u8g2_SetFont(u8g2, ui::Font::small);
            for (int line = 0; line < 4; ++line) {
                const int baseline = ui::PAGE_TOP + 11 + line * 10;
                if (line == 1 && screen.progress >= 0) {
                    const int width = ui::SCREEN_WIDTH - 1;
                    const int filled = width * (screen.progress > 100 ? 100 : screen.progress) / 100;
                    u8g2_DrawFrame(u8g2, 0, baseline - 7, width, 7);
                    if (filled > 0) u8g2_DrawBox(u8g2, 0, baseline - 7, filled, 7);
                    continue;
                }
                u8g2_DrawStr(u8g2, 0, baseline, screen.lines[line]);
            }
        }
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

// What the stop screen says in place of the motor guard's own reasons, which
// are engineering text for the log.
constexpr const char *motorSilent = "The motor stopped answering. Turn its power off and on.";
constexpr const char *motorNotReady = "The motor is not ready. Turn its power off and on.";
constexpr const char *noMotorPower = "The motor has no power. Plug in the power supply.";
// Another master is on the motor's bus and guards it, as on the test rigs. It
// allows one short touch of each stop, and both tests press for seconds.
constexpr const char *motorGuarded = "Another device guards the motor.";

const char *guardProblem() {
    const MotorSafetyTexts texts = motorSafetyTexts();
    ESP_LOGE(tag, "Motor guard: %s", texts.reason);
    return texts.motorSilent ? motorSilent : motorNotReady;
}

// "Test stopped:" and the reason, word-wrapped over the three lines below
// it (small font: 21 characters a line); a longer reason ends in "...".
Screen stoppedScreen(const char *title, const char *problem) {
    constexpr size_t columns = 21;
    Screen screen = screenOf(title, "Test stopped:", "", "", "", "Hold: exit", "");
    const char *text = problem != nullptr ? problem : "Stopped";
    // A low supply takes precedence over any other reason (Alex, 2026-12-15).
    if (boardSupply::checkNow()) {
        Serial.printf("BOARD_SUPPLY test stop shown as power lost volts=%.1f was=\"%s\"\n", boardSupply::volts(),
                      text);
        text = noMotorPower;
    }
    constexpr int lastLine = 3;
    for (int line = 1; line <= lastLine && *text != '\0'; ++line) {
        while (*text == ' ') ++text;
        size_t length = strlen(text);
        size_t take = length;
        if (length > columns) {
            take = columns;
            while (take > 0 && text[take] != ' ') --take;
            if (take == 0) take = columns;
        }
        if (line == lastLine && take < length) {
            take = std::min(take, columns - 3);
            snprintf(screen.lines[line], sizeof(screen.lines[line]), "%.*s...", static_cast<int>(take), text);
        } else {
            snprintf(screen.lines[line], sizeof(screen.lines[line]), "%.*s", static_cast<int>(take), text);
        }
        text += take;
    }
    return screen;
}

// Both tests, when the search runs out of distance without finding the rear
// stop (Alex, 2026-12-16).
const char *const noStopError = "Rear stop not found";
Screen noStopScreen(const char *title) {
    return screenOf(title, "No hard stop found.", "Check pulley screws", "Tighten belt", "", "Hold: exit",
                    "Press: retry");
}

// Keeps a stop screen up until the test is left.
template <typename Current>
void holdStopScreen(Current current) {
    while (current()) vTaskDelay(pdMS_TO_TICKS(50));
}

// Both tests' result screen, one layout (Alex, 2026-12-14): the tension,
// then what to do with the screw (a quarter turn per 10 % short, at most
// 3/4), or that the belt held.
Screen resultScreen(const char *title, const char *tension, int quarters) {
    static const char *const turns[] = {"", "1/4", "1/2", "3/4"};
    char a[32], c[32];
    snprintf(a, sizeof(a), "Tension: %s", tension);
    if (quarters > 0) {
        snprintf(c, sizeof(c), "%s turn", turns[quarters > 3 ? 3 : quarters]);
        return screenOf(title, a, "Tighten tension screw", c, "", "Hold: exit", "Press: retry");
    }
    return screenOf(title, a, "Belt held full force", "", "", "Hold: exit", "Press: retry");
}

// Set when a test session saw the belt slip: leaving it then drops the home.
// A push counts as slipped until it has been judged, because the test can end
// (a long press, a remote's link dropping) in the middle of one.
std::atomic<bool> slippedThisSession{false};

// ---------------------------------------------------------------- the run

constexpr const char *hatTitle = "Tension check";  // drawn upper case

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

    // Everything the test needs before it moves. A message for the user
    // when something is missing.
    const char *prepare() {
        if (stepper == nullptr) return "No motor";
#if OSSM_HAT_SERIAL_BACKEND
        if (getMotorSafetyStatus().receiveOnly) return motorGuarded;
        if (!forceLimit::available() || getOssmHatBusMode() != OssmHatBusMode::StepDir) return motorSilent;
        if (!forceLimit::beginFixedCap()) return "Force not readable";
        own_ = belt_tension::ownPercent(forceLimit::ownCapRegister());
        if (own_ <= tuning.contactPercent + 1) return "Servo force too low";
        if (!motorSafetyBeginNormalOperation(revision_)) return guardProblem();
        stepperTranslateFrame(StepperFrame::Native);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        if (!enableMotorOutputs()) return guardProblem();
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
        Serial.printf("BELT_TENSION contact attempt=%d contactMm=%.2f stopSteps=%ld ownRegCap=%d polarity=%d\n",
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
            const bool slippedBefore = slippedThisSession.exchange(true);
            float depth = NAN, peakAmps = 0, volts = 0;
            const bool runaway = !press(contactMm, depth, peakAmps, volts);
            if (!current()) return fail(result, "Stopped");
            if (lastError_ != nullptr && !runaway) return fail(result, lastError_);
            // Back off, drop to the contact cap, and touch the stop again.
            phase("Backing off");
            if (!moveTo(stopSteps_ - mmToSteps(tuning.backOffMm), pushMmS) || !waitFree(1500))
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
            slippedThisSession.store(slippedBefore);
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
            lastError_ = motorSilent;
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
            lastError_ = guardProblem();
            return false;
        }
        // The servo's own alarm, or a motor too hot: their pages take over.
        if (pages::endPlayForDriveGuard()) {
            lastError_ = "Stopped";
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
            lastError_ = noStopError;
            return false;
        }
        // Pressing at the contact cap now; let it settle, then read.
        if (!settle(250)) return false;
        Sample sample;
        if (!read(sample)) return false;
        contactMm = measuredMm(sample);
        stopSteps_ = refSteps_ + mmToSteps(contactMm);
        return moveTo(stopSteps_ - mmToSteps(tuning.backOffMm), pushMmS) && waitFree(1500);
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
        // Force being tested and a progress bar over this attempt's levels;
        // no phase or position lines (Alex, 2026-12-14).
        Screen screen;
        snprintf(screen.title, sizeof(screen.title), "%s", hatTitle);
        if (level_ > 0)
            snprintf(screen.lines[0], sizeof(screen.lines[0]), "Testing force %d%%", level_);
        else
            snprintf(screen.lines[0], sizeof(screen.lines[0]), "Testing force --");
        screen.progress = levelCount_ > 0 ? 100 * (levelIndex_ > 0 ? levelIndex_ - 1 : 0) / levelCount_ : 0;
        snprintf(screen.lines[2], sizeof(screen.lines[2]), "%.2fA  peak %.2fA",
                 static_cast<double>(sample.amps), static_cast<double>(peakAmps_));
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
    show(stoppedScreen(hatTitle, message));
    run.finish();
}

void testTask(void *parameter) {
    const uint64_t revision = *static_cast<uint64_t *>(parameter);
    delete static_cast<uint64_t *>(parameter);
    Run run(revision);
    showHeaderIcons = false;

    show(screenOf(hatTitle, "Rail will retract to", "test belt tension", "", "", "Hold: exit",
                  "Press: start"));
    if (!run.waitPress(presses.load())) {
        forceLimit::endFixedCap();
        vTaskDelete(nullptr);
        return;
    }
    if (const char *problem = run.prepare()) {
        showError(run, problem);
        holdStopScreen([&] { return run.current(); });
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
        if (result.error == noStopError && run.current()) {
            Serial.printf("BELT_TENSION nostop attempt=%d\n", attemptNumber);
            run.finish();
            if (!forceLimit::beginFixedCap()) {
                showError(run, "Force not readable");
                break;
            }
            show(noStopScreen(hatTitle));
            if (!run.waitPress(presses.load())) break;
            resume = 0;
            continue;
        }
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
                      "heldForce=%d slipForce=%d slip=%s below=%d ownRegCap=%d tension=%d heldA=%.2f volts=%.1f "
                      "sessionSlope=%.1f storedSlope=%.1f adviceTurns=%.3f skippedBusy=%u skippedNotOwner=%u\n",
                      attemptNumber, turnsEighths / 8.0f, advisor.totalTurns(), result.firstPercent,
                      result.heldPercent, result.slipPercent, belt_tension::slipName(result.slip),
                      below ? 1 : 0, run.own(), tension, result.heldAmps, result.volts, sessionSlope, storedSlope,
                      advice, static_cast<unsigned>(skippedBusy.load()),
                      static_cast<unsigned>(skippedNotOwner.load()));
        // The result only says what to do with the screw (Alex, 2026-12-14):
        // a quarter turn per 10 % short, at most three quarters.
        const int quarters = result.slipped ? belt_tension::tightenQuarters(tension) : 0;
        Serial.printf("BELT_TENSION advice attempt=%d tension=%d quarters=%d\n", attemptNumber, tension, quarters);
        if (result.slipped) {
            slippedEver = true;
            resume = result.slipPercent;
        } else {
            resume = 0;
        }
        char shown[16];
        if (below) snprintf(shown, sizeof(shown), "<%d%%", result.firstPercent);
        else snprintf(shown, sizeof(shown), "%d%%", tension);
        // Back off before handing over to the user's hands.
        run.finish();
        // The next attempt asks for the force again.
        if (!forceLimit::beginFixedCap()) {
            showError(run, "Force not readable");
            break;
        }
        show(resultScreen(hatTitle, shown, quarters));
        if (!run.waitPress(presses.load())) break;
        // No dial any more: the next attempt assumes the advice was followed
        // (logged as turnsBefore).
        turnsEighths = quarters * 2;
    }
    // A slipped belt moved the carriage against the motor, so the home no
    // longer describes it; every way out of the test (machine.h) drops the
    // home and the next mode homes first.
    if (slippedEver) Serial.printf("BELT_TENSION note belt slipped this session\n");
    run.finish();
    // Wait here until the long press leaves the state (an error page stays up).
    holdStopScreen([&] { return run.current(); });
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------- Tension Test Simple
//
// Full torque, no writes to the drive, nothing from the HAT in the
// algorithm. From just short of the rear stop the command steps past it in
// 0.1 mm increments; at each step the board's analog current (CSENSE) is
// logged against the commanded position, to see whether the board current
// shows where a tooth skips. When a HAT answers, its encoder position, lag
// and current are logged beside each step for validation only.
namespace simple {

// The home's stop is the step count where homing's current trip fired, which
// is past the real stop by the servo's lag at that moment: the bench (run 1,
// 2026-12-13) met the stop 1.9 mm short of it. Start 3 mm short so the scan
// begins free even if the stop estimate is off. Then step on until the
// board shows either a held stop or a skipping belt, at most 20 mm past the
// estimate (safety limit, Alex 2026-12-14).
constexpr float startBeforeMm = 3.0f;  // first step, before the stop estimate
constexpr float maxPastMm = 20.0f;     // last possible step, past it
constexpr float stepMm = 0.1f;
constexpr float stepMmS = 10.0f;
constexpr float stepAccelMmS2 = 2000.0f;  // a 0.1 mm step takes ~15 ms
constexpr float approachMmS = 20.0f;
constexpr float baselineGapMm = 5.0f;  // free spot for the baseline reading
constexpr float parkGapMm = 8.0f;      // where it waits between runs
// After each step: let the servo settle, then sample. The whole scan stays
// near the drive's 3 s stall limit (it halves output after that).
constexpr uint32_t settleMs = 15;
constexpr uint32_t sampleMs = 10;
constexpr const char *title = "Tension check";  // drawn upper case

using belt_scan::estimatedAmps;

// The board current over idle at which this machine's belt last held the
// servo's full output (x100 in NVS), the 100 % of the tension estimate.
constexpr const char *nvsFullRiseKey = "fullRise100";

float loadFullRise() {
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READONLY, &handle) != ESP_OK) return belt_scan::defaultFullRise;
    int32_t value = 0;
    const bool found = nvs_get_i32(handle, nvsFullRiseKey, &value) == ESP_OK;
    nvs_close(handle);
    return found && value > 0 ? value / 100.0f : belt_scan::defaultFullRise;
}

void storeFullRise(float rise) {
    if (!std::isfinite(rise) || rise <= 0) return;
    nvs_handle_t handle;
    if (nvs_open(nvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return;
    nvs_set_i32(handle, nvsFullRiseKey, static_cast<int32_t>(lroundf(rise * 100.0f)));
    nvs_commit(handle);
    nvs_close(handle);
}

struct Analog {
    float mean = 0;  // percent of the 12-bit range
    float max = 0;   // highest 8-read average in the window
};

// Board CSENSE over `ms`, in bursts of eight reads.
Analog readAnalog(uint32_t ms) {
    Analog out;
    uint32_t sum = 0, count = 0;
    float peak = 0;
    const uint32_t start = millis();
    do {
        uint32_t burst = 0;
        for (int i = 0; i < 8; ++i) burst += analogRead(Pins::Driver::currentSensorPin);
        sum += burst;
        count += 8;
        const float burstPercent = 100.0f * burst / 8.0f / 4096.0f;
        if (burstPercent > peak) peak = burstPercent;
        vTaskDelay(1);
    } while (millis() - start < ms);
    out.mean = count ? 100.0f * sum / static_cast<float>(count) / 4096.0f : 0;
    out.max = peak;
    return out;
}

struct Hat {
    bool valid = false;
    int32_t counts = 0;
    float amps = NAN;
};

// Validation only: never steers the test.
Hat readHat() {
    Hat out;
#if OSSM_HAT_SERIAL_BACKEND
    OssmHatTelemetry telemetry;
    if (readOssmHatTelemetry(telemetry) &&
        static_cast<uint32_t>(millis() - telemetry.updatedAtMs) <= 100) {
        out.valid = true;
        out.counts = telemetry.positionCounts;
        out.amps = telemetry.currentAmps;
    }
#endif
    return out;
}

// One step's record, printed after the scan so serial output does not
// stretch the time spent pressing the stop.
struct StepRecord {
    float cmdMm;
    float analog;
    float analogMax;
    float hatMm;
    float lagMm;
    float hatA;
    uint32_t ms;
};
constexpr int maxSteps = 240;  // 3 mm before to 20 mm past at 0.1 mm

struct Summary {
    const char *error = nullptr;
    belt_scan::Outcome outcome = belt_scan::Outcome::Running;
    float contactMm = NAN;  // first step at the homing current limit
    float slipAtMm = NAN;
    float hatSkipAtMm = NAN;  // validation only
    int steps = 0;
    float peakRise = 0;     // highest board reading above the baseline, %
    float peakAtMm = NAN;   // commanded mm past the stop where it was
};

class Scan {
  public:
    explicit Scan(uint64_t revision) : revision_(revision) {}

    bool current() const {
        return motorSafetyEventCurrent(revision_) && stateMachine->is("beltTension.idle"_s);
    }

    const char *prepare() {
        if (stepper == nullptr) return "No motor";
#if OSSM_HAT_SERIAL_BACKEND
        if (getMotorSafetyStatus().receiveOnly) return motorGuarded;
        if (!motorSafetyBeginNormalOperation(revision_)) return guardProblem();
        stepperTranslateFrame(StepperFrame::Native);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        if (!enableMotorOutputs()) return guardProblem();
        // Homing left the rear stop homingOffset past native 0.
        homeStopSteps_ = static_cast<int32_t>(Config::Driver::homingOffsetMn);
        stopSteps_ = homeStopSteps_;
        return nullptr;
#else
        return "Needs classic ESP32";
#endif
    }

    Summary run(int runNumber) {
        Summary summary;
        run_ = runNumber;
        phase_ = "Moving to stop";
        // Park, then a free 5 mm move to the baseline spot: the HAT's
        // counts over it give the encoder's direction for the log.
        if (!moveTo(stopSteps_ - mmToSteps(parkGapMm), approachMmS)) return fail(summary);
        if (!pause(150)) return fail(summary);
        const Hat before = readHat();
        if (!moveTo(stopSteps_ - mmToSteps(baselineGapMm), approachMmS)) return fail(summary);
        if (!pause(250)) return fail(summary);
        const Hat after = readHat();
        polarity_ = 1;
        if (before.valid && after.valid && after.counts < before.counts) polarity_ = -1;
        phase_ = "Baseline";
        const Analog baseline = readAnalog(300);
        baseline_ = baseline.mean;
        refValid_ = after.valid;
        refCounts_ = after.counts;
        refMm_ = -baselineGapMm;
        unsigned regCap = 0;
#if OSSM_HAT_SERIAL_BACKEND
        if (after.valid) regCap = forceLimit::knownCapRegister();  // log only: full torque is the drive's own
#endif
        Serial.printf("BELT_SCAN start run=%d baseline=%.2f baselineMax=%.2f hat=%d polarity=%d regCap=%u "
                      "startMm=%.2f endMm=%.2f stepMm=%.2f settleMs=%u sampleMs=%u stopShiftMm=%.2f\n",
                      run_, baseline.mean, baseline.max, after.valid ? 1 : 0, polarity_, regCap,
                      -startBeforeMm, maxPastMm, stepMm, static_cast<unsigned>(settleMs),
                      static_cast<unsigned>(sampleMs), stopShiftMm());
        if (!moveTo(stopSteps_ - mmToSteps(startBeforeMm), approachMmS)) return fail(summary);
        phase_ = "Stepping";
        const int total = std::min(maxSteps - 1, static_cast<int>(lroundf((startBeforeMm + maxPastMm) / stepMm)));
        total_ = total;
        StepRecord *records = new (std::nothrow) StepRecord[maxSteps];
        if (records == nullptr) {
            lastError_ = "Out of memory";
            return fail(summary);
        }
        const bool slippedBefore = slippedThisSession.exchange(true);
        int recorded = 0;
        belt_scan::Detector detector;
        const uint32_t startedAt = millis();
        for (int i = 0; i <= total; ++i) {
            const float mm = -startBeforeMm + i * stepMm;
            if (i > 0 && !moveTo(stopSteps_ + mmToSteps(mm), stepMmS, stepAccelMmS2)) {
                delete[] records;
                return fail(summary);
            }
            if (!pause(settleMs)) {
                delete[] records;
                return fail(summary);
            }
            const Analog analog = readAnalog(sampleMs);
            const Hat hat = readHat();
            const float rise = analog.mean - baseline_;
            float hatMm = NAN, lagMm = NAN;
            if (hat.valid && refValid_) {
                hatMm = refMm_ + static_cast<float>(polarity_ * (hat.counts - refCounts_) / countsPerMm);
                lagMm = mm - hatMm;
            }
            if (recorded < maxSteps)
                records[recorded++] = {mm, analog.mean, analog.max, hatMm, lagMm, hat.amps, millis() - startedAt};
            ++summary.steps;
            if (rise > summary.peakRise) {
                summary.peakRise = rise;
                summary.peakAtMm = mm;
            }
            // The decision: board current and commanded position only.
            const belt_scan::Outcome outcome = detector.update(mm, rise);
            step_ = i;
            stepMm_ = mm;
            rise_ = rise;
            hatA_ = hat.amps;
            lag_ = lagMm;
            live(true);
            if (detector.touching()) benchBeltTouching();
            if (outcome != belt_scan::Outcome::Running) break;
        }
        summary.outcome = detector.outcome();
        benchBeltJudged();
        if (detector.touching()) summary.contactMm = detector.contactMm();
        if (summary.outcome == belt_scan::Outcome::Held) slippedThisSession.store(slippedBefore);
        if (summary.outcome == belt_scan::Outcome::Slip) summary.slipAtMm = detector.slipAtMm();
        if (detector.touching()) {
            // Report the force the belt held: the detector's peak.
            summary.peakRise = detector.peak();
            summary.peakAtMm = detector.peakAtMm();
        }
        const uint32_t pressedMs = millis() - startedAt;
        phase_ = "Backing off";
        const bool parked = moveTo(stopSteps_ - mmToSteps(parkGapMm), approachMmS);
        for (int i = 0; i < recorded; ++i) {
            const StepRecord &rec = records[i];
            if (i > 0 && !std::isfinite(summary.hatSkipAtMm) && std::isfinite(rec.hatMm) &&
                std::isfinite(records[i - 1].hatMm) &&
                belt_scan::hatSkipped(records[i - 1].cmdMm, records[i - 1].hatMm, rec.cmdMm, rec.hatMm,
                                     records[i - 1].lagMm, rec.lagMm))
                summary.hatSkipAtMm = rec.cmdMm;
            Serial.printf("BELT_SCAN step run=%d i=%d cmdMm=%.2f rise=%.2f estA~=%.2f analog=%.2f analogMax=%.2f "
                          "hatMm=%.3f lagMm=%.3f hatA=%.3f ms=%lu\n",
                          run_, i, rec.cmdMm, rec.analog - baseline_, estimatedAmps(rec.analog - baseline_),
                          rec.analog, rec.analogMax, rec.hatMm,
                          rec.lagMm, rec.hatA, static_cast<unsigned long>(rec.ms));
        }
        delete[] records;
        Serial.printf("BELT_SCAN end run=%d outcome=%s contactMm=%.2f slipAtMm=%.2f hatSkipAtMm=%.2f steps=%d "
                      "peakRise=%.2f peakEstA~=%.2f peakAtMm=%.2f ms=%lu\n", run_,
                      belt_scan::outcomeName(summary.outcome), summary.contactMm, summary.slipAtMm,
                      summary.hatSkipAtMm, summary.steps, summary.peakRise, estimatedAmps(summary.peakRise),
                      summary.peakAtMm,
                      static_cast<unsigned long>(pressedMs));
        if (!parked) return fail(summary);
        if (summary.outcome == belt_scan::Outcome::Slip) moveStopAfterSlip(summary.slipAtMm);
        return summary;
    }

    // mm the stop estimate has moved past where homing found it.
    float stopShiftMm() const {
        return static_cast<float>(stopSteps_ - homeStopSteps_) / Config::Driver::stepsPerMM;
    }

    // Leave the carriage off the stop.
    void park() {
        if (current() && stepper != nullptr) moveTo(stopSteps_ - mmToSteps(parkGapMm), approachMmS);
    }

    const char *lastError() const { return lastError_; }

  private:
    // A skipped tooth moves where the stop is to the motor. The next run
    // takes the place the motor stopped at after the skip as the stop (Alex,
    // 2026-12-14); it still starts 3 mm short of it. No cap on the total
    // shift: the 20 mm limit is per run only (Alex, 2026-12-14).
    void moveStopAfterSlip(float slipAtMm) {
        const int32_t moved = stopSteps_ + mmToSteps(slipAtMm);
        const float shiftMm = static_cast<float>(moved - homeStopSteps_) / Config::Driver::stepsPerMM;
        Serial.printf("BELT_SCAN stop run=%d why=slip slipAtMm=%.2f oldShiftMm=%.2f newShiftMm=%.2f\n", run_,
                      slipAtMm, stopShiftMm(), shiftMm);
        stopSteps_ = moved;
    }

    static int32_t mmToSteps(float mm) { return static_cast<int32_t>(lroundf(mm * Config::Driver::stepsPerMM)); }

    Summary &fail(Summary &summary) {
        summary.error = lastError_ ? lastError_ : "Stopped";
        if (stepper != nullptr) stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
        return summary;
    }

    bool usable() {
        if (!current()) {
            lastError_ = "Stopped";
            return false;
        }
        if (!motorSafetyCanEnableOutputs()) {
            lastError_ = guardProblem();
            return false;
        }
        // The servo's own alarm, or a motor too hot: their pages take over.
        if (pages::endPlayForDriveGuard()) {
            lastError_ = "Stopped";
            return false;
        }
        return true;
    }

    bool moveTo(int32_t target, float speedMmS, float accel = accelMmS2) {
        lastError_ = nullptr;
        if (!usable()) return false;
        stepper->setAcceleration(static_cast<int32_t>(accel * Config::Driver::stepsPerMM));
        stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * Config::Driver::stepsPerMM));
        if (stepper->moveToForOwner(target, revision_, motorSafetyEventCurrent, false) != 0) {
            lastError_ = "Move refused";
            return false;
        }
        while (stepper->isRunning()) {
            if (!usable()) {
                stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent);
                return false;
            }
            live(false);
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        return usable();
    }

    bool pause(uint32_t ms) {
        const uint32_t start = millis();
        while (millis() - start < ms) {
            if (!usable()) return false;
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        return true;
    }

    // At most ten frames a second; `measured` adds the last step's numbers.
    void live(bool measured) {
        const uint32_t now = millis();
        // Fewer frames while stepping: a frame takes the bus for a while.
        if (drawnAt_ != 0 && now - drawnAt_ < (measured ? 300u : 100u)) return;
        drawnAt_ = now ? now : 1;
        Screen screen;
        snprintf(screen.title, sizeof(screen.title), "%s", title);
        snprintf(screen.lines[0], sizeof(screen.lines[0]), "Run %d  %.20s", run_, phase_);
        if (measured || step_ > 0) {
            snprintf(screen.lines[1], sizeof(screen.lines[1]), "Step %d/%d %+.1fmm", step_, total_,
                     static_cast<double>(stepMm_));
            snprintf(screen.lines[2], sizeof(screen.lines[2]), "Board +%.1f%% ~%.2fA",
                     static_cast<double>(rise_), static_cast<double>(std::max(0.0f, estimatedAmps(rise_))));
            if (std::isfinite(hatA_))
                snprintf(screen.lines[3], sizeof(screen.lines[3]), "HAT %.2fA lag %.2f",
                         static_cast<double>(hatA_), static_cast<double>(lag_));
        }
        snprintf(screen.footerLeft, sizeof(screen.footerLeft), "Hold: stop");
        show(screen);
    }

    uint64_t revision_;
    int run_ = 0;
    int32_t homeStopSteps_ = 0;  // where homing found the stop
    int32_t stopSteps_ = 0;      // current estimate, moved by skips
    int polarity_ = 1;
    bool refValid_ = false;
    int32_t refCounts_ = 0;
    float refMm_ = 0;
    float baseline_ = 0;
    const char *lastError_ = nullptr;
    const char *phase_ = "";
    int step_ = 0;
    int total_ = 0;
    float stepMm_ = 0;
    float rise_ = 0;
    float hatA_ = NAN;
    float lag_ = NAN;
    uint32_t drawnAt_ = 0;
};

// Shows `screen` and waits for a press. False when the test was left.
bool waitPress(Scan &scan, const Screen &screen) {
    show(screen);
    const uint32_t since = presses.load();
    ScreenPacer pacer;
    while (scan.current()) {
        if (presses.load() != since) return true;
        pacer.wait();
    }
    return false;
}

void task(void *parameter) {
    const uint64_t revision = *static_cast<uint64_t *>(parameter);
    delete static_cast<uint64_t *>(parameter);
    Scan scan(revision);
    showHeaderIcons = false;
    const bool started = waitPress(scan, screenOf(title, "Rail will retract to", "test belt tension", "", "",
                                                   "Hold: exit", "Press: start"));
    const char *problem = started && scan.current() ? scan.prepare() : "Stopped";
    int runNumber = 0;
    const int turnsEighths = 0;  // no turns prompt for now
    float totalTurns = 0;
    float fullRise = loadFullRise();
    while (problem == nullptr && scan.current()) {
        ++runNumber;
        totalTurns += turnsEighths / 8.0f;
        Serial.printf("BELT_SCAN turns run=%d turnsBefore=%.3f totalTurns=%.3f\n", runNumber,
                      turnsEighths / 8.0f, totalTurns);
        const bool slippedBefore = slippedThisSession.load();
        const Summary summary = scan.run(runNumber);
        if (summary.error != nullptr) {
            problem = summary.error;
            break;
        }
        // A supply that cuts out under the press drops the current like a
        // slipping belt (bench, 2026-12-15). Let the supply settle, then
        // check the board's own reading before calling it a slip.
        if (summary.outcome == belt_scan::Outcome::Slip) {
            vTaskDelay(pdMS_TO_TICKS(500));
            if (boardSupply::checkNow()) {
                Serial.printf("BELT_SCAN slip was power loss run=%d volts=%.1f\n", runNumber,
                              boardSupply::volts());
                slippedThisSession.store(slippedBefore);
                problem = noMotorPower;
                break;
            }
        }
        const double amps = std::max(0.0f, estimatedAmps(summary.peakRise));
        int tension = -1;
        if (summary.outcome == belt_scan::Outcome::Slip)
            tension = belt_scan::tensionPercent(summary.peakRise, fullRise);
        else if (summary.outcome == belt_scan::Outcome::Held)
            tension = 100;
        Serial.printf("BELT_SCAN result run=%d outcome=%s tension=%d peakRise=%.2f peakEstA~=%.2f fullRise=%.2f "
                      "turnsBefore=%.3f totalTurns=%.3f\n",
                      runNumber, belt_scan::outcomeName(summary.outcome), tension, summary.peakRise,
                      estimatedAmps(summary.peakRise), fullRise, turnsEighths / 8.0f, totalTurns);
        Screen done;
        char shown[16];
        switch (summary.outcome) {
            case belt_scan::Outcome::Slip:
                snprintf(shown, sizeof(shown), "%d%%", tension);
                done = resultScreen(title, shown, belt_tension::tightenQuarters(tension));
                break;
            case belt_scan::Outcome::Held:
                // The plateau this machine reaches is its 100 %.
                fullRise = summary.peakRise;
                storeFullRise(fullRise);
                done = resultScreen(title, "100%", 0);
                break;
            default: {
                char peak[32];
                snprintf(peak, sizeof(peak), "Peak ~%.2fA", amps);
                if (summary.steps > 0 && std::isfinite(summary.contactMm))
                    done = screenOf(title, "No decision", peak, "", "", "Hold: exit", "Press: retry");
                else
                    done = noStopScreen(title);
                break;
            }
        }
        if (!waitPress(scan, done)) break;
    }
    if (problem != nullptr && scan.current()) {
        ESP_LOGE(tag, "%s", problem);
        Serial.printf("BELT_SCAN error \"%s\"\n", problem);
        show(stoppedScreen(title, problem));
        scan.park();
    }
    holdStopScreen([&] { return scan.current(); });
    vTaskDelete(nullptr);
}

}  // namespace simple

}  // namespace

void select(bool simpleTest) { simpleMode = simpleTest; }

void start() {
    screenClaim = claimScreen();
    presses = 0;
    slippedThisSession = false;
    skippedBusy = 0;
    skippedNotOwner = 0;
    auto *revision = new (std::nothrow) uint64_t(getMotorSafetyStatus().controlRevision);
    if (revision == nullptr) return;
    TaskFunction_t entry = simpleMode.load() ? simple::task : testTask;
    if (!Tasks::startOperation(entry, "beltTension", 6 * configMINIMAL_STACK_SIZE, nullptr, revision)) {
        delete revision;
    }
}

void press() { presses.fetch_add(1); }

namespace {
std::atomic<bool> resumeAfterHomingFlag{false};
}

void setResumeAfterHoming(bool resume) { resumeAfterHomingFlag.store(resume); }

bool resumeAfterHoming() { return resumeAfterHomingFlag.load(); }

bool beltSlippedThisSession() { return slippedThisSession.load(); }

void pretendSlip() { slippedThisSession.store(true); }

void forgetSlip() { slippedThisSession.store(false); }

namespace {
std::atomic<bool> rehomeNotice{false};
}

void noteRehomeAfterSlip() { rehomeNotice.store(true); }

bool takeRehomeNotice() { return rehomeNotice.exchange(false); }

}  // namespace belt_tension_test
