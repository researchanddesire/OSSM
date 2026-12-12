#include "drive_lab.h"

#include "services/ossmHat.h"

#if defined(OSSM_DRIVE_LAB) && OSSM_HAT_SERIAL_BACKEND

#include <Arduino.h>
#include <esp_log.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <new>

#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "drive_tuning_logic.h"
#include "live_tune_logic.h"
#include "ossm/state/menu.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/driveTuning.h"
#include "services/encoder.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace drive_lab {
namespace {

constexpr const char *tag = "DriveLab";
constexpr int clicksPerRow = 3;
constexpr int visibleRows = 5;
constexpr float mmPerRev = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

std::atomic<uint32_t> pressCount{0};
std::atomic<uint32_t> backCount{0};
// One lab task at a time: a new one waits for the last to put the drive back.
std::atomic<bool> taskRunning{false};

// Live tune's serial requests (consoleCommand), taken by the lab's task.
// A gain request is the wanted value + 1 (0 = none).
std::atomic<uint32_t> liveWanted07{0};
std::atomic<uint32_t> liveWanted05{0};
std::atomic<uint32_t> liveWanted06{0};
std::atomic<int32_t> liveSpeedRequest{-1};
std::atomic<bool> liveOwnRequest{false};
std::atomic<bool> liveStatusRequest{false};
std::atomic<bool> liveStartRequest{false};
std::atomic<bool> liveRunning{false};
std::atomic<bool> liveLeaveRequest{false};
// Live tune's bench settings (live_tune::Settings), kept across runs until
// a restart; serial `livetune ratio|trip|dwell|where` changes them.
std::atomic<int32_t> liveRatioX100{125};
std::atomic<int32_t> liveTripX100{200};
std::atomic<int32_t> liveDwellMs{0};
std::atomic<bool> liveAtTurns{true};

live_tune::Settings liveSettings() {
    live_tune::Settings settings;
    settings.ratio = live_tune::clampRatio(liveRatioX100.load() / 100.0f);
    settings.tripMm = live_tune::clampTrip(liveTripX100.load() / 100.0f);
    settings.dwellMs = live_tune::clampDwell(liveDwellMs.load());
    settings.atTurns = liveAtTurns.load();
    return settings;
}

struct Start {
    uint32_t screen;
    uint64_t revision;
};

enum class Input : uint8_t { None, Press, Back, Leave };

// One move from standstill to standstill and the time after it.
struct StepResult {
    bool done = false;     // ran to the end and was measured
    bool aborted = false;  // stopped by the abort limits
    bool timedOut = false;
    bool left = false;     // the lab was left
    float lagMm = 0;
    float overshootMm = 0;
    float finalErrorMm = 0;
    float peakAmps = 0;
    float peakSpeedMmS = 0;
    uint32_t settleMs = 0;
    bool settled = false;
    uint32_t crossings = 0;
    uint32_t moveMs = 0;
    uint32_t samples = 0;
};

// The gentle way between test positions, on whatever the drive holds.
constexpr float travelMmS = 80.0f;
constexpr float travelMmS2 = 1000.0f;
// The step the gain sweeps measure: brisk enough to show the loops' dynamics.
constexpr float stepMmS = 250.0f;
constexpr float stepMmS2 = 5000.0f;
constexpr uint32_t settleWindowMs = 700;

class Lab {
  public:
    Lab(uint32_t screen, uint64_t revision) : screen_(screen), revision_(revision) {}

    void run();

  private:
    uint32_t screen_;
    uint64_t revision_;
    uint32_t seenPresses_ = pressCount.load();
    uint32_t seenBacks_ = backCount.load();
    float strokeMm_ = 0;
    float baseMm_ = 0;
    float stepSizeMm_ = 0;
    char lines_[12][24] = {};
    const char *rows_[12] = {};

    // ── Lab state and input ────────────────────────────────────────────
    bool inLab() const {
        return motorSafetyEventCurrent(revision_) &&
               (stateMachine->is("driveLab"_s) || stateMachine->is("driveLab.idle"_s));
    }
    void syncInput() {
        seenPresses_ = pressCount.load();
        seenBacks_ = backCount.load();
    }
    Input takeInput() {
        if (!inLab()) return Input::Leave;
        const uint32_t presses = pressCount.load();
        if (presses != seenPresses_) {
            seenPresses_ = presses;
            return Input::Press;
        }
        const uint32_t backs = backCount.load();
        if (backs != seenBacks_) {
            seenBacks_ = backs;
            return Input::Back;
        }
        return Input::None;
    }

    // ── Screen ─────────────────────────────────────────────────────────
    void draw(const char *title, const char *const *rows, int count, int highlight, int first) {
        if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return;
        if (inLab() && ownsScreen(screen_)) {
            u8g2_t *u8g2 = display.getU8g2();
            ui::clearPage(u8g2, true, true);
            u8g2_SetMaxClipWindow(u8g2);
            u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
            u8g2_SetDrawColor(u8g2, 1);
            u8g2_DrawStr(u8g2, 0, 8, title);
            u8g2_DrawHLine(u8g2, 0, 10, 128);
            for (int i = 0; i < visibleRows && first + i < count; ++i) {
                const int y = 21 + 10 * i;
                if (first + i == highlight) {
                    u8g2_DrawBox(u8g2, 0, y - 9, 128, 10);
                    u8g2_SetDrawColor(u8g2, 0);
                }
                u8g2_DrawStr(u8g2, 1, y, rows[first + i]);
                u8g2_SetDrawColor(u8g2, 1);
            }
            flushDisplay();
        }
        xSemaphoreGive(displayMutex);
    }

    int firstFor(int row, int count) const {
        int first = row - visibleRows / 2;
        if (first > count - visibleRows) first = count - visibleRows;
        return first < 0 ? 0 : first;
    }

    // A list to choose from: the chosen row, or -1 (back) / -2 (left), or
    // -3 for a serial `livetune start` (only where `liveStart`).
    int choose(const char *title, const char *const *rows, int count, int start = 0, bool liveStart = false) {
        encoder.setBoundaries(0, clicksPerRow * count - 1, true);
        encoder.setAcceleration(0);
        encoder.setEncoderValue(start * clicksPerRow);
        syncInput();
        int row = start;
        bool redraw = true;
        ScreenPacer pacer;
        for (;;) {
            const int candidate = encoder.readEncoder() / clicksPerRow;
            if (candidate >= 0 && candidate < count && candidate != row) {
                row = candidate;
                redraw = true;
            }
            if (redraw) {
                draw(title, rows, count, row, firstFor(row, count));
                redraw = false;
            }
            if (liveStart && liveStartRequest.exchange(false)) return -3;
            switch (takeInput()) {
                case Input::Press: return row;
                case Input::Back: return -1;
                case Input::Leave: return -2;
                default: break;
            }
            pacer.wait();
        }
    }

    // A page of text (scrolls with the encoder). True on a press, false on a
    // double press or when the lab was left.
    bool page(const char *title, const char *const *rows, int count) {
        const int scroll = count > visibleRows ? count - visibleRows : 0;
        encoder.setBoundaries(0, clicksPerRow * scroll, false);
        encoder.setAcceleration(0);
        encoder.setEncoderValue(0);
        syncInput();
        int first = -1;
        ScreenPacer pacer;
        for (;;) {
            int wanted = encoder.readEncoder() / clicksPerRow;
            if (wanted < 0) wanted = 0;
            if (wanted > scroll) wanted = scroll;
            if (wanted != first) {
                first = wanted;
                draw(title, rows, count, -1, first);
            }
            switch (takeInput()) {
                case Input::Press: return true;
                case Input::Back:
                case Input::Leave: return false;
                default: break;
            }
            pacer.wait();
        }
    }

    // Short status while a test runs (no input).
    void status(const char *title, const char *a, const char *b = "", const char *c = "") {
        const char *rows[] = {a, b, c};
        draw(title, rows, 3, -1, 0);
    }

    __attribute__((format(printf, 3, 4))) void setLine(int i, const char *format, ...) {
        va_list args;
        va_start(args, format);
        vsnprintf(lines_[i], sizeof(lines_[i]), format, args);
        va_end(args);
        rows_[i] = lines_[i];
    }

    // ── Motion ─────────────────────────────────────────────────────────
    // Depth: millimetres out from home, positive outwards (the native frame
    // counts outwards negative).
    static int32_t toSteps(float depthMm) {
        return -static_cast<int32_t>(std::lround(depthMm * Config::Driver::stepsPerMM));
    }
    static float commandedDepth() {
        return -static_cast<float>(stepper->getCurrentPosition()) / Config::Driver::stepsPerMM;
    }
    static bool measured(float &depthMm, uint32_t &sequence, uint32_t &atMs) {
        MotorPositionSample sample;
        if (!readMotorPositionSample(sample)) return false;
        depthMm = -sample.positionMm;
        sequence = sample.sequence;
        atMs = sample.sampledAtMs;
        return true;
    }
    void command(float depthMm, float speedMmS, float accelMmS2) {
        if (depthMm < 0) depthMm = 0;
        if (depthMm > strokeMm_) depthMm = strokeMm_;
        stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * Config::Driver::stepsPerMM));
        stepper->setAcceleration(static_cast<int32_t>(accelMmS2 * Config::Driver::stepsPerMM));
        stepper->moveToForOwner(toSteps(depthMm), revision_, motorSafetyEventCurrent, false);
    }
    void stop() { stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent); }
    bool waitStopped(uint32_t timeoutMs) {
        const uint32_t start = millis();
        while (stepper->isRunning()) {
            if (!inLab() || millis() - start > timeoutMs) return false;
            vTaskDelay(1);
        }
        return true;
    }
    // Travel gently to `depthMm` and let the carriage settle there.
    bool travel(float depthMm) {
        command(depthMm, travelMmS, travelMmS2);
        if (!waitStopped(10000)) {
            stop();
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(250));
        return inLab();
    }

    // Move to `toMm` and measure the move and `windowMs` after it.
    StepResult step(float toMm, float speedMmS, float accelMmS2, uint32_t windowMs,
                    drive_tuning::AbortLimits limits = {}) {
        StepResult result;
        drive_tuning::StepAnalyzer analyzer(0.1f, 100);
        const float from = commandedDepth();
        const float distance = std::fabs(toMm - from);
        // Time the move should take, and a generous margin for a carriage
        // that cannot keep up.
        const uint32_t expected = static_cast<uint32_t>(
            1000.0f * (distance / speedMmS + speedMmS / accelMmS2)) + 200;
        const uint32_t start = millis();
        analyzer.start(from, toMm, start);
        command(toMm, speedMmS, accelMmS2);
        uint32_t lastSequence = 0;
        uint32_t windowEnd = 0;
        for (;;) {
            const uint32_t now = millis();
            if (!inLab()) {
                stop();
                result.left = true;
                return result;
            }
            if (!analyzer.commandFinished() && !stepper->isRunning()) {
                analyzer.commandDone(now);
                windowEnd = now + windowMs;
            }
            float depth = 0;
            uint32_t sequence = 0, at = 0;
            if (measured(depth, sequence, at) && sequence != lastSequence) {
                lastSequence = sequence;
                OssmHatTelemetry telemetry;
                const bool haveTelemetry = readOssmHatTelemetry(telemetry);
                const float amps = haveTelemetry ? telemetry.currentAmps : NAN;
                const float commanded = commandedDepth();
                analyzer.sample(at, commanded, depth, amps);
                if (haveTelemetry) {
                    const float speed = std::fabs(telemetry.speedRpm) * mmPerRev / 60.0f;
                    if (speed > result.peakSpeedMmS) result.peakSpeedMmS = speed;
                }
                if (drive_tuning::shouldAbort(limits, commanded - depth, amps,
                                              haveTelemetry ? telemetry.alarm : 0)) {
                    stop();
                    waitStopped(2000);
                    result.aborted = true;
                    ESP_LOGW(tag, "Step stopped: lag %.1f mm, %.2f A", commanded - depth, amps);
                    break;
                }
            }
            if (analyzer.commandFinished() && static_cast<int32_t>(now - windowEnd) >= 0) {
                result.done = true;
                break;
            }
            if (now - start > expected * 3 + 3000) {
                stop();
                waitStopped(2000);
                result.timedOut = true;
                break;
            }
            vTaskDelay(1);
        }
        result.lagMm = analyzer.peakLagMm();
        result.overshootMm = analyzer.overshootMm();
        result.finalErrorMm = analyzer.finalErrorMm();
        result.peakAmps = analyzer.peakAmps();
        result.settleMs = analyzer.settleMs();
        result.settled = analyzer.settled();
        result.crossings = analyzer.crossings();
        result.moveMs = analyzer.moveMs();
        result.samples = analyzer.samples();
        return result;
    }

    static void logStep(const char *test, uint16_t reg, uint16_t value, const char *move,
                        float speedMmS, const StepResult &r) {
        Serial.printf("DRIVELAB,%s,0x%02X,%u,%s,%.0f,%s,%.3f,%.3f,%lu,%d,%lu,%.3f,%.2f,%.0f,%lu,%lu\n",
                      test, static_cast<unsigned>(reg), static_cast<unsigned>(value), move, speedMmS,
                      r.aborted ? "abort" : (r.timedOut ? "timeout" : (r.done ? "ok" : "left")),
                      r.lagMm, r.overshootMm, static_cast<unsigned long>(r.settleMs), r.settled ? 1 : 0,
                      static_cast<unsigned long>(r.crossings), r.finalErrorMm, r.peakAmps,
                      r.peakSpeedMmS, static_cast<unsigned long>(r.moveMs),
                      static_cast<unsigned long>(r.samples));
    }

    // ── Setup ──────────────────────────────────────────────────────────
    bool prepare();
    void finish();

    // ── Tests ──────────────────────────────────────────────────────────
    void registerCheck();
    void gainSweep(uint16_t reg);
    void pushTest();
    void capSpeedTest();
    void followingErrorTest();
    void manualTune();
    void liveTune();
    void putBack();
    bool confirm(const char *title, const char *a, const char *b, const char *c = "Press: start");
};

bool Lab::confirm(const char *title, const char *a, const char *b, const char *c) {
    const char *rows[] = {a, b, "", c, "Dbl press: back"};
    return page(title, rows, 5);
}

bool Lab::prepare() {
    status("Drive Tuning Lab", "Reading the drive...");
    if (!motorSafetyEventCurrent(revision_)) return false;
    if (!motorSafetyBeginNormalOperation(revision_)) {
        stateMachine->process_event(MotorSafetyFault{revision_});
        return false;
    }
    // As Simple Penetration: the counter in the native frame, normal DIR.
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!motorSafetyEventCurrent(revision_) || !enableMotorOutputs()) {
        stateMachine->process_event(MotorSafetyFault{revision_});
        return false;
    }
    strokeMm_ = calibration.measuredStrokeSteps / Config::Driver::stepsPerMM;
    float depth = 0;
    uint32_t sequence = 0, at = 0;
    if (!measured(depth, sequence, at)) {
        const char *rows[] = {"No measured carriage", "position. Leave, home", "again, and retry."};
        page("Not available", rows, 3);
        return false;
    }
    // Tests work around a quarter of the stroke out, in steps of up to 30 mm.
    baseMm_ = std::fmax(15.0f, strokeMm_ * 0.25f);
    stepSizeMm_ = std::fmin(30.0f, strokeMm_ * 0.4f);
    if (baseMm_ + stepSizeMm_ > strokeMm_ - 10.0f) stepSizeMm_ = strokeMm_ - 10.0f - baseMm_;
    if (stepSizeMm_ < 5.0f || !driveTuning::beginSession(4000)) {
        const char *rows[] = {"The drive cannot be", "tuned here: it needs", "an OSSM HAT as the", "bus's only master and", "STEP/DIR control."};
        page("Not available", rows, 5);
        return false;
    }
    Serial.printf("DRIVELAB,session,stroke=%.1f,base=%.1f,step=%.1f,own03=%u,own05=%u,own06=%u,own07=%u,own18=%u\n",
                  strokeMm_, baseMm_, stepSizeMm_,
                  driveTuning::original(0x03), driveTuning::original(0x05),
                  driveTuning::original(0x06), driveTuning::original(0x07),
                  driveTuning::original(0x18));
    return true;
}

void Lab::finish() {
    stop();
    waitStopped(1500);
    if (!driveTuning::endSession(2000))
        ESP_LOGE(tag, "The drive's own values were not confirmed back; homing tries again");
}

void Lab::run() {
    if (!prepare()) {
        driveTuning::endSession(2000);
        if (inLab()) stateMachine->process_event(ReturnToMenu{});
        return;
    }
    const char *tests[] = {
        "Register check",  "Position gain 0x07", "Speed gain 0x05",
        "Speed integ 0x06", "Push test (feel)",  "Cap vs speed 0x18",
        "Follow error 0x0C", "Manual tune",      "Live tune (moving)",
        "Put drive back",    "Exit",
    };
    constexpr int testCount = sizeof(tests) / sizeof(tests[0]);
    int row = 0;
    while (inLab()) {
        // The carriage waits at the test position between tests.
        int chosen = choose("Drive Tuning Lab", tests, testCount, row, true);
        if (chosen == -2) break;
        if (chosen == -3) chosen = 8;
        if (chosen < 0) continue;
        row = chosen;
        switch (chosen) {
            case 0: registerCheck(); break;
            case 1: gainSweep(drive_tuning::positionGainRegister); break;
            case 2: gainSweep(drive_tuning::speedGainRegister); break;
            case 3: gainSweep(drive_tuning::speedIntegralRegister); break;
            case 4: pushTest(); break;
            case 5: capSpeedTest(); break;
            case 6: followingErrorTest(); break;
            case 7: manualTune(); break;
            case 8: liveTune(); break;
            case 9: putBack(); break;
            default:
                stateMachine->process_event(ReturnToMenu{});
                break;
        }
        // Whatever a test changed goes back before the next one.
        if (inLab()) driveTuning::restoreAndWait(2000);
    }
    finish();
}

// Which registers accept a RAM write while the drive is in STEP/DIR control
// (register 0x00 = 0), and whether the drive keeps the value: each is moved a
// little and put back, the carriage standing still.
void Lab::registerCheck() {
    if (!confirm("Register check", "Writes each register", "a little off and back.")) return;
    if (!travel(baseMm_)) return;
    int line = 0;
    for (uint16_t reg : drive_tuning::registers) {
        if (!inLab()) return;
        // The output enable belongs to teach by hand, not to the Lab.
        if (reg == drive_tuning::outputEnableRegister) continue;
        const uint16_t own = driveTuning::original(reg);
        if (own == 0) {
            setLine(line++, "%02X not read", static_cast<unsigned>(reg));
            continue;
        }
        int32_t probe;
        switch (reg) {
            case drive_tuning::accelerationRegister: probe = own < 30000 ? own + 1000 : own - 1000; break;
            case drive_tuning::outputCapRegister: probe = own - 50; break;
            default: probe = std::lround(own * 1.1f); break;
        }
        char progress[24];
        snprintf(progress, sizeof(progress), "0x%02X: %u -> %ld", static_cast<unsigned>(reg),
                 static_cast<unsigned>(own), static_cast<long>(probe));
        status("Register check", progress);
        uint16_t sent = 0;
        const auto there = driveTuning::set(reg, probe, &sent);
        const auto back = driveTuning::set(reg, own);
        setLine(line++, "%02X %u>%u %s/%s", static_cast<unsigned>(reg), static_cast<unsigned>(own),
                static_cast<unsigned>(sent),
                there == driveTuning::Result::Applied ? "ok" : (there == driveTuning::Result::Rejected ? "REJ" : "--"),
                back == driveTuning::Result::Applied ? "ok" : (back == driveTuning::Result::Rejected ? "REJ" : "--"));
        Serial.printf("DRIVELAB,register,0x%02X,%u,%u,%s,%s\n", static_cast<unsigned>(reg),
                      static_cast<unsigned>(own), static_cast<unsigned>(sent),
                      driveTuning::resultName(there), driveTuning::resultName(back));
    }
    page("Reg  own>test out/bk", rows_, line);
}

// One register over a sweep around the drive's own value: at each setting a
// step out and a step back, measured for lag, overshoot and settling.
void Lab::gainSweep(uint16_t reg) {
    const uint16_t own = driveTuning::original(reg);
    char title[24];
    snprintf(title, sizeof(title), "Sweep 0x%02X own %u", static_cast<unsigned>(reg), static_cast<unsigned>(own));
    if (own == 0) {
        const char *rows[] = {"The drive's value", "could not be read."};
        page(title, rows, 2);
        return;
    }
    uint16_t values[drive_tuning::maxSweep];
    const size_t count = drive_tuning::sweep(reg, own, values);
    char what[24];
    snprintf(what, sizeof(what), "%u settings, %.0f mm", static_cast<unsigned>(count), stepSizeMm_);
    if (!confirm(title, what, "steps at 250 mm/s.")) return;
    if (!travel(baseMm_)) return;
    setLine(0, "  val  lag   os  set");
    int line = 1;
    for (size_t i = 0; i < count && inLab(); ++i) {
        char progress[24];
        snprintf(progress, sizeof(progress), "0x%02X = %u (%u/%u)", static_cast<unsigned>(reg),
                 static_cast<unsigned>(values[i]), static_cast<unsigned>(i + 1), static_cast<unsigned>(count));
        status(title, progress, "Long press: stop");
        uint16_t sent = 0;
        const auto written = driveTuning::set(reg, values[i], &sent);
        if (written != driveTuning::Result::Applied) {
            setLine(line++, "%5u %s", static_cast<unsigned>(values[i]), driveTuning::resultName(written));
            Serial.printf("DRIVELAB,sweep,0x%02X,%u,write,%s\n", static_cast<unsigned>(reg),
                          static_cast<unsigned>(values[i]), driveTuning::resultName(written));
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(300));
        const auto out = step(baseMm_ + stepSizeMm_, stepMmS, stepMmS2, settleWindowMs);
        logStep("sweep", reg, sent, "out", stepMmS, out);
        if (out.left) return;
        StepResult in;
        if (!out.aborted && !out.timedOut) {
            in = step(baseMm_, stepMmS, stepMmS2, settleWindowMs);
            logStep("sweep", reg, sent, "back", stepMmS, in);
            if (in.left) return;
        }
        if (out.aborted || out.timedOut || in.aborted || in.timedOut) {
            setLine(line++, "%5u %s", static_cast<unsigned>(sent), out.timedOut || in.timedOut ? "timeout" : "stopped");
            // Back to the test position on the drive's own value.
            driveTuning::set(reg, own);
            travel(baseMm_);
            continue;
        }
        const uint32_t settle = std::max<uint32_t>(out.settled ? out.settleMs : 9999, in.settled ? in.settleMs : 9999);
        setLine(line++, "%5u %4.1f %4.2f %4lu", static_cast<unsigned>(sent),
                0.5f * (out.lagMm + in.lagMm), std::fmax(out.overshootMm, in.overshootMm),
                static_cast<unsigned long>(settle));
    }
    driveTuning::set(reg, own);
    page(title, rows_, line);
}

// Feel: the carriage holds still under three sets of gains while the person
// pushes the rod by hand and lets go. How far it gave, the current it took,
// and where it came to rest.
void Lab::pushTest() {
    if (!confirm("Push test", "Hold, push the rod in", "and out by hand, let go.")) return;
    const drive_tuning::Gains own{driveTuning::original(drive_tuning::speedGainRegister),
                                  driveTuning::original(drive_tuning::speedIntegralRegister),
                                  driveTuning::original(drive_tuning::positionGainRegister)};
    if (own.speedGain == 0 || own.speedIntegral == 0 || own.positionGain == 0) {
        const char *rows[] = {"The drive's gains", "could not be read."};
        page("Push test", rows, 2);
        return;
    }
    const float hold = baseMm_ + stepSizeMm_ * 0.5f;
    if (!travel(hold)) return;
    const char *names[] = {"Soft", "Stock", "Stiff"};
    const drive_tuning::Preset presets[] = {drive_tuning::Preset::Soft, drive_tuning::Preset::Stock,
                                            drive_tuning::Preset::Stiff};
    setLine(0, "      off   A  A/mm");
    int line = 1;
    for (int p = 0; p < 3 && inLab(); ++p) {
        const auto gains = drive_tuning::presetGains(presets[p], own);
        const bool ok =
            driveTuning::set(drive_tuning::speedIntegralRegister, gains.speedIntegral) == driveTuning::Result::Applied &&
            driveTuning::set(drive_tuning::speedGainRegister, gains.speedGain) == driveTuning::Result::Applied &&
            driveTuning::set(drive_tuning::positionGainRegister, gains.positionGain) == driveTuning::Result::Applied;
        if (!ok) {
            setLine(line++, "%-5s write failed", names[p]);
            continue;
        }
        float start = 0;
        uint32_t sequence = 0, at = 0;
        vTaskDelay(pdMS_TO_TICKS(300));
        if (!measured(start, sequence, at)) {
            setLine(line++, "%-5s no reading", names[p]);
            continue;
        }
        drive_tuning::PushAnalyzer push;
        push.start(start);
        syncInput();
        uint32_t lastSequence = sequence;
        uint32_t drawnAt = 0;
        Input input = Input::None;
        char title[24];
        snprintf(title, sizeof(title), "Push: %s", names[p]);
        while ((input = takeInput()) == Input::None) {
            float depth = 0;
            if (measured(depth, sequence, at) && sequence != lastSequence) {
                lastSequence = sequence;
                OssmHatTelemetry telemetry;
                const float amps = readOssmHatTelemetry(telemetry) ? telemetry.currentAmps : NAN;
                push.sample(depth, amps);
                if (millis() - drawnAt > 150) {
                    drawnAt = millis();
                    char a[24], b[24];
                    snprintf(a, sizeof(a), "now %+5.2f mm %4.2f A", depth - start, amps);
                    snprintf(b, sizeof(b), "max %5.2f mm %4.2f A", push.peakMm(), push.ampsAtPeak());
                    status(title, a, b, "Press when done");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        if (input != Input::Press) break;
        Serial.printf("DRIVELAB,push,%s,%u,%u,%u,%.3f,%.3f,%.3f,%.3f\n", names[p],
                      static_cast<unsigned>(gains.speedGain), static_cast<unsigned>(gains.speedIntegral),
                      static_cast<unsigned>(gains.positionGain), push.peakMm(), push.ampsAtPeak(),
                      push.peakAmps(), push.restMm());
        setLine(line++, "%-5s %4.1f %4.2f %4.2f", names[p], push.peakMm(), push.ampsAtPeak(),
                push.stiffnessAPerMm());
        // Back where it was held, in case the push moved it for good.
        travel(hold);
    }
    driveTuning::restoreAndWait(2000);
    page("Push test", rows_, line);
}

// The output cap against speed: at each cap a long stroke at three speeds,
// the speed the carriage reached and how far it fell behind. Nothing may
// touch the rod.
void Lab::capSpeedTest() {
    if (!confirm("Cap vs speed", "Strokes at 100/300/600", "mm/s. Rod must be free.")) return;
    const uint16_t own = driveTuning::original(drive_tuning::outputCapRegister);
    uint16_t caps[drive_tuning::maxSweep];
    const size_t count = drive_tuning::sweep(drive_tuning::outputCapRegister, own, caps);
    const float speeds[] = {100.0f, 300.0f, 600.0f};
    const float near = 10.0f;
    const float far = std::fmin(near + strokeMm_ * 0.6f, strokeMm_ - 10.0f);
    if (!travel(near)) return;
    setLine(0, "cap  v100 v300 v600");
    int line = 1;
    drive_tuning::AbortLimits limits;
    limits.lagMm = 25.0f;
    for (size_t i = 0; i < count && inLab(); ++i) {
        char progress[24];
        snprintf(progress, sizeof(progress), "cap %u%% (%u/%u)", static_cast<unsigned>(caps[i] / 10),
                 static_cast<unsigned>(i + 1), static_cast<unsigned>(count));
        status("Cap vs speed", progress, "Long press: stop");
        if (driveTuning::set(drive_tuning::outputCapRegister, caps[i]) != driveTuning::Result::Applied) {
            setLine(line++, "%3u%% write failed", static_cast<unsigned>(caps[i] / 10));
            continue;
        }
        char cells[3][6] = {};
        for (int s = 0; s < 3; ++s) {
            const float speed = std::fmin(speeds[s], Config::Driver::maxSpeedMmPerSecond);
            const auto out = step(far, speed, 5000.0f, 300, limits);
            logStep("cap", drive_tuning::outputCapRegister, caps[i], "out", speed, out);
            if (out.left) return;
            if (out.done) snprintf(cells[s], sizeof(cells[s]), "%4.0f", out.peakSpeedMmS);
            else snprintf(cells[s], sizeof(cells[s]), "%s", out.aborted ? "lag" : "slow");
            // Back slowly on the same cap, then on to the next speed.
            if (!travel(near)) return;
        }
        setLine(line++, "%3u%% %4s %4s %4s", static_cast<unsigned>(caps[i] / 10), cells[0], cells[1], cells[2]);
    }
    driveTuning::restoreAndWait(2000);
    page("Cap vs speed", rows_, line);
}

// What registers 0x0C/0x0D report while moving, against the lag this board
// measures (command minus encoder): every read is the full one for the test.
void Lab::followingErrorTest() {
    if (!confirm("Follow error", "0x0C/0x0D vs measured", "lag at 50/150/300.")) return;
    if (!travel(baseMm_)) return;
    const float speeds[] = {50.0f, 150.0f, 300.0f};
    setLine(0, "spd  own  drv  slope");
    int line = 1;
    for (float speed : speeds) {
        if (!inLab()) return;
        char progress[24];
        snprintf(progress, sizeof(progress), "%.0f mm/s", speed);
        status("Follow error", progress);
        float ownPeak = 0, drivePeak = 0, sumXY = 0, sumXX = 0;
        uint32_t pairs = 0;
        for (int leg = 0; leg < 2 && inLab(); ++leg) {
            const float to = leg == 0 ? baseMm_ + stepSizeMm_ : baseMm_;
            command(to, speed, 2000.0f);
            uint32_t lastFrame = 0;
            const uint32_t start = millis();
            uint32_t stoppedAt = 0;
            while (inLab()) {
                requestOssmHatDriveConfigRead();
                int32_t counts = 0;
                uint32_t frameAt = 0;
                if (driveTuning::followingErrorCounts(counts, frameAt) && frameAt != lastFrame) {
                    lastFrame = frameAt;
                    float depth = 0;
                    uint32_t sequence = 0, at = 0;
                    if (measured(depth, sequence, at)) {
                        const float own = commandedDepth() - depth;
                        const float drive = counts / drive_tuning::countsPerMm;
                        ownPeak = std::fmax(ownPeak, std::fabs(own));
                        drivePeak = std::fmax(drivePeak, std::fabs(drive));
                        sumXY += own * drive;
                        sumXX += own * own;
                        ++pairs;
                        Serial.printf("DRIVELAB_FE,%lu,%.0f,%.3f,%.3f,%ld\n", static_cast<unsigned long>(frameAt),
                                      speed, own, drive, static_cast<long>(counts));
                    }
                }
                if (!stepper->isRunning()) {
                    if (!stoppedAt) stoppedAt = millis();
                    if (millis() - stoppedAt > 400) break;
                }
                if (millis() - start > 15000) {
                    stop();
                    break;
                }
                vTaskDelay(1);
            }
        }
        // Least-squares slope of the drive's figure on ours: 1 = same thing,
        // -1 = same thing with the other sign.
        const float slope = sumXX > 0 ? sumXY / sumXX : 0;
        Serial.printf("DRIVELAB,follow,%.0f,%.3f,%.3f,%.3f,%lu\n", speed, ownPeak, drivePeak, slope,
                      static_cast<unsigned long>(pairs));
        setLine(line++, "%3.0f %4.2f %4.2f %+5.2f", speed, ownPeak, drivePeak, slope);
    }
    page("Follow error", rows_, line);
}

// One register at a time, any value in its range: the carriage holds still
// (push it to feel the difference), a press applies the value and runs the
// sweep's step once. Settings made here add up across registers while in
// Manual tune; leaving it (double press on its list) puts the drive back.
void Lab::manualTune() {
    const char *names[] = {"0x03 accel ramp", "0x05 speed P", "0x06 speed integ",
                           "0x07 position KP", "0x18 output cap"};
    int row = 0;
    if (!travel(baseMm_)) return;
    while (inLab()) {
        const int chosen = choose("Manual tune", names, 5, row);
        if (chosen < 0) return;
        row = chosen;
        const uint16_t reg = drive_tuning::registers[chosen];
        const uint16_t own = driveTuning::original(reg);
        if (own == 0) continue;
        // Turn: 1 % steps from 25 % to 400 % of the drive's own value
        // (0x03: 100 rpm/s steps).
        const bool ramp = reg == drive_tuning::accelerationRegister;
        const uint16_t now = driveTuning::current(reg) ? driveTuning::current(reg) : own;
        if (ramp) {
            encoder.setBoundaries(1, 601, false);
            encoder.setEncoderValue(now / 100);
        } else {
            encoder.setBoundaries(25, 400, false);
            encoder.setEncoderValue(static_cast<long>(std::lround(100.0f * now / own)));
        }
        encoder.setAcceleration(50);
        syncInput();
        uint16_t shaped = 0;
        long lastClick = -1;
        uint32_t drawnAt = 0;
        uint32_t lastSequence = 0;
        float hold = 0;
        uint32_t sequence = 0, at = 0;
        measured(hold, sequence, at);
        char result[24] = "Press: apply+step";
        ScreenPacer pacer;
        for (;;) {
            const long click = encoder.readEncoder();
            if (click != lastClick) {
                lastClick = click;
                const int32_t value = ramp ? click * 100 : static_cast<int32_t>(std::lround(own * click / 100.0f));
                shaped = drive_tuning::shape(reg, value, own);
                drawnAt = 0;
            }
            float depth = hold;
            float amps = NAN;
            const bool fresh = measured(depth, sequence, at) && sequence != lastSequence;
            if (fresh) lastSequence = sequence;
            {
                OssmHatTelemetry telemetry;
                if (readOssmHatTelemetry(telemetry)) amps = telemetry.currentAmps;
                if (millis() - drawnAt > 150) {
                    drawnAt = millis();
                    char a[24], b[24], c[24];
                    snprintf(a, sizeof(a), "own %u now %u", static_cast<unsigned>(own),
                             static_cast<unsigned>(driveTuning::current(reg)));
                    snprintf(b, sizeof(b), "set %u", static_cast<unsigned>(shaped));
                    snprintf(c, sizeof(c), "off %+5.2f %4.2f A", depth - hold, amps);
                    const char *rows[] = {a, b, c, result, "Dbl press: back"};
                    draw(names[chosen], rows, 5, -1, 0);
                }
            }
            const Input input = takeInput();
            if (input == Input::Leave) return;
            if (input == Input::Back) break;
            if (input == Input::Press) {
                const auto written = driveTuning::set(reg, shaped);
                if (written != driveTuning::Result::Applied) {
                    snprintf(result, sizeof(result), "write %s", driveTuning::resultName(written));
                } else {
                    const auto out = step(baseMm_ + stepSizeMm_, stepMmS, stepMmS2, settleWindowMs);
                    logStep("manual", reg, shaped, "out", stepMmS, out);
                    StepResult in;
                    if (out.done) {
                        in = step(baseMm_, stepMmS, stepMmS2, settleWindowMs);
                        logStep("manual", reg, shaped, "back", stepMmS, in);
                    }
                    if (out.left || in.left) return;
                    if (!out.done || !in.done) {
                        snprintf(result, sizeof(result), "step stopped");
                        travel(baseMm_);
                    } else {
                        snprintf(result, sizeof(result), "lag%.1f os%.2f %lu", 0.5f * (out.lagMm + in.lagMm),
                                 std::fmax(out.overshootMm, in.overshootMm),
                                 static_cast<unsigned long>(std::max<uint32_t>(out.settleMs, in.settleMs)));
                    }
                    measured(hold, sequence, at);
                }
                drawnAt = 0;
                syncInput();
            }
            pacer.wait();
        }
    }
}

// The three loop gains changed while the carriage strokes, so they can be
// felt (docs/drive-tuning-lab.md, "Live tune"). Turn: the selected line's
// value; press: the next line (0x07, 0x05, 0x06, speed); double press: back.
// Each change is written once the knob rests, one step (Settings::ratio)
// per turn-round, while the carriage stands still between strokes; the
// next stroke waits until the following error around the write has been
// judged. A write that makes the carriage jump stops the stroke and puts
// the drive's own values back.
void Lab::liveTune() {
    using namespace live_tune;
    const uint16_t regs[3] = {drive_tuning::positionGainRegister, drive_tuning::speedGainRegister,
                              drive_tuning::speedIntegralRegister};
    const char *names[3] = {"07", "05", "06"};
    uint16_t own[3], held[3];
    int32_t wanted[3];
    for (int i = 0; i < 3; ++i) {
        own[i] = driveTuning::original(regs[i]);
        held[i] = driveTuning::current(regs[i]) ? driveTuning::current(regs[i]) : own[i];
        wanted[i] = held[i];
        if (own[i] == 0) {
            const char *rows[] = {"The drive's own", "gains are not known.", "Leave and retry."};
            page("Live tune", rows, 3);
            return;
        }
    }
    if (!travel(baseMm_)) return;
    const float low = baseMm_;
    float high = baseMm_ + std::fmax(stepSizeMm_, std::fmin(60.0f, strokeMm_ * 0.4f));
    if (high > strokeMm_ - 10.0f) high = strokeMm_ - 10.0f;
    if (high - low < 5.0f) {
        const char *rows[] = {"The stroke is too", "short for live tune."};
        page("Live tune", rows, 2);
        return;
    }
    constexpr float accelMmS2 = 1000.0f;
    // Moving: a carriage this far behind, or this much current, stops it.
    const drive_tuning::AbortLimits limits{20.0f, 3.5f};
    liveWanted07 = liveWanted05 = liveWanted06 = 0;
    liveSpeedRequest = -1;
    liveOwnRequest = false;
    liveLeaveRequest = false;
    liveRunning = true;
    {
        const auto settings = liveSettings();
        Serial.printf("DRIVELAB,live,start,low=%.1f,high=%.1f,own07=%u,own05=%u,own06=%u,ratio=%.2f,trip=%.2f,"
                      "dwell=%lu,where=%s\n",
                      low, high, own[0], own[1], own[2], settings.ratio, settings.tripMm,
                      static_cast<unsigned long>(settings.dwellMs), settings.atTurns ? "turn" : "stroke");
    }

    float speed = defaultSpeedMmS;
    int selected = 0;
    auto setKnob = [&]() {
        if (selected < 3) {
            const KnobRange r = knobRange(regs[selected]);
            encoder.setBoundaries(r.minimum, r.maximum, false);
            encoder.setEncoderValue(valueToKnob(regs[selected], static_cast<uint16_t>(wanted[selected]), own[selected]));
        } else {
            encoder.setBoundaries(static_cast<long>(minSpeedMmS), static_cast<long>(maxSpeedMmS), false);
            encoder.setEncoderValue(std::lround(speed));
        }
        encoder.setAcceleration(50);
    };
    setKnob();
    syncInput();
    long lastKnob = encoder.readEncoder();
    JumpMeter meter;
    bool goingOut = false;
    bool stopped = false;
    uint32_t knobMovedAt = 0, lastWrite = 0, drawnAt = 0, statAt = 0, lastSequence = 0;
    // When the current turn-round began (0: stroking), and whether it has
    // had its write.
    uint32_t turnAt = 0;
    bool wroteThisTurn = false;
    // A turn-round's write waits this long for the carriage to settle.
    constexpr uint32_t turnSettleMs = 40;
    uint32_t writes = 0, overPass = 0;
    float worstJump = 0, lastErr = NAN, amps = NAN;
    int writingIndex = -1;
    bool writingAtTurn = false;
    uint16_t writingFrom = 0;
    char note[24] = "";
    auto printStatus = [&](const char *why) {
        Serial.printf("DRIVELAB,livestat,%s,p07=%u,p05=%u,p06=%u,want07=%ld,want05=%ld,want06=%ld,speed=%.0f,"
                      "err=%.2f,amps=%.2f,writes=%lu,worstJump=%.2f,overPass=%lu,stopped=%d\n",
                      why, held[0], held[1], held[2], static_cast<long>(wanted[0]), static_cast<long>(wanted[1]),
                      static_cast<long>(wanted[2]), speed, lastErr, amps, static_cast<unsigned long>(writes),
                      worstJump, static_cast<unsigned long>(overPass), stopped ? 1 : 0);
    };
    auto putBackOwn = [&](const char *why) {
        stop();
        waitStopped(3000);
        const bool back = driveTuning::restoreAndWait(2000);
        for (int i = 0; i < 3; ++i) held[i] = static_cast<uint16_t>(wanted[i] = own[i]);
        stopped = true;
        setKnob();
        Serial.printf("DRIVELAB,live,stopped,%s,restored=%d\n", why, back ? 1 : 0);
    };

    ScreenPacer pacer;
    while (inLab()) {
        const uint32_t now = millis();
        // ── Input ──
        const Input input = takeInput();
        if (input == Input::Leave || input == Input::Back || liveLeaveRequest.exchange(false)) break;
        if (input == Input::Press) {
            if (stopped) {
                // Press after a stop: stroke again at the drive's own gains.
                stopped = false;
                note[0] = '\0';
            } else {
                selected = (selected + 1) % 4;
                setKnob();
            }
            lastKnob = encoder.readEncoder();
            drawnAt = 0;
        }
        const long knob = encoder.readEncoder();
        if (knob != lastKnob) {
            lastKnob = knob;
            knobMovedAt = now;
            if (selected < 3) wanted[selected] = knobToValue(regs[selected], knob, own[selected]);
            else speed = clampSpeed(static_cast<float>(knob));
            drawnAt = 0;
        }
        // ── Serial requests ──
        std::atomic<uint32_t> *requests[3] = {&liveWanted07, &liveWanted05, &liveWanted06};
        for (int i = 0; i < 3; ++i) {
            const uint32_t request = requests[i]->exchange(0);
            if (request == 0) continue;
            wanted[i] = static_cast<int32_t>(request - 1);
            if (selected == i) setKnob(), lastKnob = encoder.readEncoder();
        }
        const int32_t speedRequest = liveSpeedRequest.exchange(-1);
        if (speedRequest >= 0) {
            speed = clampSpeed(static_cast<float>(speedRequest));
            if (selected == 3) setKnob(), lastKnob = encoder.readEncoder();
        }
        if (liveOwnRequest.exchange(false)) {
            for (int i = 0; i < 3; ++i) wanted[i] = own[i];
            setKnob();
            lastKnob = encoder.readEncoder();
        }
        if (liveStatusRequest.exchange(false)) printStatus("asked");

        // ── Stroke: the next one starts once a turn-round's write is judged ──
        const auto settings = liveSettings();
        const bool running = stepper->isRunning();
        if (stopped || running) {
            turnAt = 0;
        } else if (turnAt == 0) {
            turnAt = now == 0 ? 1 : now;
            wroteThisTurn = false;
        }
        const bool atTurn = turnAt != 0 && static_cast<int32_t>(now - turnAt) >= static_cast<int32_t>(turnSettleMs);
        const bool canWrite = !stopped && !meter.measuring() && writingIndex < 0 &&
                              static_cast<int32_t>(now - knobMovedAt) >= static_cast<int32_t>(knobRestMs) &&
                              static_cast<int32_t>(now - lastWrite) >= static_cast<int32_t>(writeGapMs) &&
                              mayWrite(settings, atTurn) && !(settings.atTurns && wroteThisTurn);
        int pending = -1;
        uint16_t pendingValue = 0;
        for (int i = 0; canWrite && i < 3 && pending < 0; ++i) {
            const uint16_t next = stepToward(regs[i], held[i], wanted[i], own[i], settings.ratio);
            if (next != held[i]) {
                pending = i;
                pendingValue = next;
            }
        }
        if (turnAt != 0) {
            // Stay at the turn-round while its write is out or being judged,
            // and for the dwell.
            const bool judging = writingIndex >= 0 || meter.measuring();
            const bool writeDue = settings.atTurns && !wroteThisTurn && pending >= 0;
            bool anyWanted = false;
            for (int i = 0; i < 3; ++i)
                anyWanted = anyWanted || stepToward(regs[i], held[i], wanted[i], own[i], settings.ratio) != held[i];
            // Wait out the settle only when there is something to write.
            const bool settling = settings.atTurns && !atTurn && !wroteThisTurn && anyWanted &&
                                  static_cast<int32_t>(now - knobMovedAt) >= static_cast<int32_t>(knobRestMs);
            if (!judging && !writeDue && !settling &&
                static_cast<int32_t>(now - turnAt) >= static_cast<int32_t>(settings.dwellMs)) {
                goingOut = !goingOut;
                command(goingOut ? high : low, speed, accelMmS2);
                turnAt = 0;
            }
        }

        // ── Following error and the jump around each write ──
        float depth = 0;
        uint32_t sequence = 0, at = 0;
        if (measured(depth, sequence, at) && sequence != lastSequence) {
            lastSequence = sequence;
            lastErr = commandedDepth() - depth;
            meter.sample(lastErr, at);
            OssmHatTelemetry telemetry;
            const bool haveTelemetry = readOssmHatTelemetry(telemetry);
            amps = haveTelemetry ? telemetry.currentAmps : NAN;
            if (!stopped && drive_tuning::shouldAbort(limits, lastErr, amps, haveTelemetry ? telemetry.alarm : 0)) {
                snprintf(note, sizeof(note), "stop lag%.0f %.1fA", lastErr, amps);
                Serial.printf("DRIVELAB,live,abort,err=%.2f,amps=%.2f,alarm=0x%02X\n", lastErr, amps,
                              haveTelemetry ? static_cast<unsigned>(telemetry.alarm) : 0u);
                putBackOwn("abort");
            }
        }
        if (meter.done()) {
            meter.clearDone();
            const float jump = meter.jumpMm();
            if (jump > worstJump) worstJump = jump;
            if (jump > passJumpMm) ++overPass;
            if (writingIndex >= 0)
                Serial.printf("DRIVELAB,live,write,0x%02X,%u,%u,speed=%.0f,out=%d,turn=%d,baseline=%.2f,after=%.2f,jump=%.2f\n",
                              static_cast<unsigned>(regs[writingIndex]), writingFrom, held[writingIndex], speed,
                              goingOut ? 1 : 0, writingAtTurn ? 1 : 0, meter.baselineMm(), meter.afterMm(), jump);
            if (meter.stops(settings.tripMm) && !stopped) {
                snprintf(note, sizeof(note), "jump %.1fmm: stop", jump);
                putBackOwn("jump");
            }
            writingIndex = -1;
        }

        // ── Writes: one step, after the knob rests, between jump windows ──
        if (canWrite && pending >= 0 && !stopped) {
            for (int i = pending; i == pending; ++i) {
                const uint16_t next = pendingValue;
                if (turnAt != 0) wroteThisTurn = true;
                uint16_t sent = 0;
                const auto result = driveTuning::set(regs[i], next, &sent, 1000);
                lastWrite = millis();
                if (result == driveTuning::Result::Applied) {
                    writingIndex = i;
                    writingAtTurn = turnAt != 0;
                    writingFrom = held[i];
                    held[i] = sent;
                    ++writes;
                    meter.wrote(lastWrite);
                } else {
                    // Not asked again until it is changed.
                    wanted[i] = held[i];
                    snprintf(note, sizeof(note), "0x%02X %s", static_cast<unsigned>(regs[i]),
                             driveTuning::resultName(result));
                    Serial.printf("DRIVELAB,live,failed,0x%02X,%u,%s\n", static_cast<unsigned>(regs[i]), next,
                                  driveTuning::resultName(result));
                }
                drawnAt = 0;
                break;
            }
        }
        if (now - statAt >= 1000) {
            statAt = now;
            printStatus("tick");
        }

        // ── Screen ──
        if (drawnAt == 0 || now - drawnAt > 200) {
            drawnAt = now == 0 ? 1 : now;
            for (int i = 0; i < 3; ++i)
                setLine(i, "%s %5u%c%5ld /%u", names[i], held[i], wanted[i] != held[i] ? '>' : ' ',
                        static_cast<long>(wanted[i]), own[i]);
            setLine(3, "spd %3.0f mm/s", speed);
            if (note[0] != '\0') setLine(4, "%s", note);
            else setLine(4, "lag%5.1f jmp%4.2f", lastErr, worstJump);
            draw(stopped ? "Live tune: press=go" : "Live tune", rows_, 5, selected, 0);
        }
        pacer.wait();
    }
    liveRunning = false;
    stop();
    waitStopped(3000);
    printStatus("end");
    if (inLab()) travel(baseMm_);
}

void Lab::putBack() {
    status("Put drive back", "Writing the drive's", "own values...");
    const bool back = driveTuning::restoreAndWait(3000);
    const char *rows[] = {back ? "The drive has its" : "Not confirmed. Turn", back ? "own values back." : "the motor off and on."};
    page("Put drive back", rows, 2);
}

void labTask(void *parameter) {
    const Start start = *static_cast<Start *>(parameter);
    delete static_cast<Start *>(parameter);
    // A lab that is still putting the drive back finishes first.
    for (int i = 0; i < 300 && taskRunning.exchange(true); ++i) vTaskDelay(pdMS_TO_TICKS(10));
    showHeaderIcons = false;
    {
        auto *lab = new (std::nothrow) Lab(start.screen, start.revision);
        if (lab) {
            lab->run();
            delete lab;
        } else {
            ESP_LOGE(tag, "No memory for the lab");
            driveTuning::restore();
        }
    }
    taskRunning = false;
    vTaskDelete(nullptr);
}

}  // namespace

void start() {
    auto *context = new (std::nothrow) Start{claimScreen(), getMotorSafetyStatus().controlRevision};
    if (!context) return;
    if (!Tasks::startOperation(labTask, "driveLabTask", 7 * configMINIMAL_STACK_SIZE, nullptr, context,
                               Tasks::operationTaskCore, 2)) {
        delete context;
    }
}

void press() { pressCount.fetch_add(1); }

bool consoleCommand(const char *command) {
    if (strncmp(command, "livetune", 8) != 0 || (command[8] != '\0' && command[8] != ' ')) return false;
    const char *rest = command[8] == ' ' ? command + 9 : command + 8;
    unsigned reg = 0;
    long value = 0;
    if (strcmp(rest, "start") == 0) {
        // From the menu: into the lab, then Live tune. In the lab's list: Live tune.
        const bool inMenu = stateMachine != nullptr && stateMachine->is("menu.idle"_s);
        const bool inLab = stateMachine != nullptr && stateMachine->is("driveLab.idle"_s);
        // Only where it will be taken, so a stale request never opens it later.
        if (inMenu || inLab) liveStartRequest = true;
        const bool pressed = inMenu && pressMenuEntryForRemote(Menu::DriveLab);
        if (inMenu && !pressed) liveStartRequest = false;
        Serial.printf("DRIVELAB,live,startRequest,%s\n", pressed ? "menu" : inLab ? "lab" : "refused");
        return true;
    }
    // Bench settings: taken at once, also before Live tune starts.
    float number = NAN;
    char where[8] = "";
    if (sscanf(rest, "ratio %f", &number) == 1) {
        liveRatioX100 = static_cast<int32_t>(std::lround(live_tune::clampRatio(number) * 100.0f));
    } else if (sscanf(rest, "trip %f", &number) == 1) {
        liveTripX100 = static_cast<int32_t>(std::lround(live_tune::clampTrip(number) * 100.0f));
    } else if (sscanf(rest, "dwell %f", &number) == 1) {
        liveDwellMs = static_cast<int32_t>(live_tune::clampDwell(static_cast<int32_t>(number)));
    } else if (sscanf(rest, "where %7s", where) == 1 && (strcmp(where, "turn") == 0 || strcmp(where, "stroke") == 0)) {
        liveAtTurns = strcmp(where, "turn") == 0;
    } else {
        number = NAN;
        where[0] = '\0';
    }
    if (std::isfinite(number) || where[0] != '\0') {
        const auto settings = liveSettings();
        Serial.printf("DRIVELAB,live,settings,ratio=%.2f,trip=%.2f,dwell=%lu,where=%s\n", settings.ratio,
                      settings.tripMm, static_cast<unsigned long>(settings.dwellMs),
                      settings.atTurns ? "turn" : "stroke");
        return true;
    }
    if (!liveRunning.load()) {
        Serial.println("DRIVELAB,live,notRunning (Drive Tuning Lab > Live tune, or `livetune start`)");
        return true;
    }
    if (rest[0] == '\0') liveStatusRequest = true;
    else if (strcmp(rest, "own") == 0) liveOwnRequest = true;
    else if (strcmp(rest, "stop") == 0) liveLeaveRequest = true;
    else if (sscanf(rest, "speed %ld", &value) == 1 && value >= 0) liveSpeedRequest = static_cast<int32_t>(value);
    else if (sscanf(rest, "%x %ld", &reg, &value) == 2 && value >= 0 && value < 65535) {
        const uint32_t request = static_cast<uint32_t>(value) + 1;
        if (reg == 0x07) liveWanted07 = request;
        else if (reg == 0x05) liveWanted05 = request;
        else if (reg == 0x06) liveWanted06 = request;
        else {
            Serial.println("DRIVELAB,live,refused (only 07, 05, 06 and speed)");
            return true;
        }
    } else {
        Serial.println("DRIVELAB,live,usage: livetune [start|own|stop|speed <mm/s>|07|05|06 <value>|ratio <x>|trip <mm>|dwell <ms>|where turn|stroke]");
        return true;
    }
    Serial.printf("DRIVELAB,live,ok,%s\n", rest);
    return true;
}

void back() { backCount.fetch_add(1); }

}  // namespace drive_lab

#else  // Not the drive-lab build, or no serial HAT backend (the ALT board).

namespace drive_lab {
bool consoleCommand(const char *) { return false; }
void start() {}
void press() {}
void back() {}
}  // namespace drive_lab

#endif
