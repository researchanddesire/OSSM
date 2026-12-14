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
#include <new>

#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "drive_tuning_logic.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "services/board.h"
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
constexpr float mmPerRev = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

std::atomic<uint32_t> pressCount{0};
std::atomic<uint32_t> backCount{0};
// One lab task at a time: a new one waits for the last to put the drive back.
std::atomic<bool> taskRunning{false};

struct Start {
    uint32_t screen;
    uint64_t revision;
};

enum class Input : uint8_t { None, Press, Back, Leave };

// The four settings on the live screen, in the order a press cycles them.
struct Setting {
    const char *name;
    uint16_t reg;
};
constexpr Setting settings[] = {
    {"spd", drive_tuning::speedGainRegister},      // 0x05 speed proportional
    {"pos", drive_tuning::positionGainRegister},   // 0x07 position KP
    {"int", drive_tuning::speedIntegralRegister},  // 0x06 speed integral time
    {"cur", drive_tuning::outputCapRegister},      // 0x18 output (PWM) cap
};
constexpr int settingCount = sizeof(settings) / sizeof(settings[0]);

// Stop the stroke when the carriage trails the command this far, or draws
// this much: a setting that makes the loop unstable must not keep driving.
constexpr float abortLagMm = 25.0f;
constexpr float abortAmps = 4.0f;
constexpr uint32_t screenMs = 150;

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
    float nearMm_ = 0;
    float farMm_ = 0;
    uint16_t own_[settingCount] = {};
    uint16_t asked_[settingCount] = {};
    int32_t dial_[settingCount] = {};
    drive_tuning::CommandHistory history_;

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
    // A title and up to five rows; `highlight` is drawn inverted (-1: none).
    void draw(const char *title, const char *const *rows, int count, int highlight) {
        if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return;
        if (inLab() && ownsScreen(screen_)) {
            u8g2_t *u8g2 = display.getU8g2();
            ui::clearPage(u8g2, true, true);
            u8g2_SetMaxClipWindow(u8g2);
            u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
            u8g2_SetDrawColor(u8g2, 1);
            u8g2_DrawStr(u8g2, 0, 8, title);
            u8g2_DrawHLine(u8g2, 0, 10, 128);
            for (int i = 0; i < 5 && i < count; ++i) {
                const int y = 21 + 10 * i;
                if (i == highlight) {
                    u8g2_DrawBox(u8g2, 0, y - 9, 128, 10);
                    u8g2_SetDrawColor(u8g2, 0);
                }
                u8g2_DrawStr(u8g2, 1, y, rows[i]);
                u8g2_SetDrawColor(u8g2, 1);
            }
            flushDisplay();
        }
        xSemaphoreGive(displayMutex);
    }
    // A message until a press (true) or a double press / leaving (false).
    bool message(const char *title, const char *const *rows, int count) {
        draw(title, rows, count, -1);
        syncInput();
        ScreenPacer pacer;
        for (;;) {
            switch (takeInput()) {
                case Input::Press: return true;
                case Input::Back:
                case Input::Leave: return false;
                default: break;
            }
            pacer.wait();
        }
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
    static bool measured(float &depthMm, uint32_t &sequence, uint32_t *atMs = nullptr) {
        MotorPositionSample sample;
        if (!readMotorPositionSample(sample)) return false;
        depthMm = -sample.positionMm;
        sequence = sample.sequence;
        if (atMs) *atMs = sample.sampledAtMs;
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
    // Ramps take about a quarter of the stroke at any speed.
    float accelFor(float speedMmS) const {
        return std::fmax(500.0f, 2.0f * speedMmS * speedMmS / std::fmax(10.0f, farMm_ - nearMm_));
    }

    // ── Settings ───────────────────────────────────────────────────────
    void loadDial(int i) {
        const auto dial = drive_tuning::liveDial(settings[i].reg, own_[i], asked_[i]);
        dial_[i] = dial.at;
        encoder.setBoundaries(dial.minimum, dial.maximum, false);
        // The gains span thousands of steps: a quick spin moves fast.
        encoder.setAcceleration(settings[i].reg == drive_tuning::outputCapRegister ? 0 : 250);
        encoder.setEncoderValue(dial.at);
    }
    void ask(int i, uint16_t value) {
        uint16_t sent = value;
        if (!driveTuning::request(settings[i].reg, value, &sent)) {
            ESP_LOGW(tag, "0x%02X = %u not accepted", static_cast<unsigned>(settings[i].reg), value);
            return;
        }
        asked_[i] = sent;
        Serial.printf("DRIVELAB,set,%s,0x%02X,%u,own=%u\n", settings[i].name,
                      static_cast<unsigned>(settings[i].reg), static_cast<unsigned>(sent),
                      static_cast<unsigned>(own_[i]));
    }
    void formatSetting(int i, char *out, size_t size) const {
        const uint16_t now = driveTuning::current(settings[i].reg);
        // '*': asked for, not yet read back from the drive.
        const char pending = now == asked_[i] ? ' ' : '*';
        if (settings[i].reg == drive_tuning::outputCapRegister) {
            snprintf(out, size, "%s %4u %2u%%%c own%2u%%", settings[i].name, static_cast<unsigned>(asked_[i]),
                     static_cast<unsigned>(asked_[i] / 10), pending, static_cast<unsigned>(own_[i] / 10));
        } else if (settings[i].reg == drive_tuning::speedIntegralRegister && asked_[i] >= 2000) {
            // The manual: "Speed KI is set to 2000 to cancel the integral action."
            snprintf(out, size, "%s %5u off%c", settings[i].name, static_cast<unsigned>(asked_[i]), pending);
        } else {
            const unsigned percent = own_[i] ? static_cast<unsigned>(std::lround(100.0f * asked_[i] / own_[i])) : 0;
            snprintf(out, size, "%s %5u %3u%%%c", settings[i].name, static_cast<unsigned>(asked_[i]), percent,
                     pending);
        }
    }

    bool prepare();
    bool knobAtZero();
    void live();
};

bool Lab::prepare() {
    const char *reading[] = {"Reading the drive..."};
    draw("Live tune", reading, 1, -1);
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
    nearMm_ = 10.0f;
    farMm_ = std::fmin(nearMm_ + strokeMm_ * 0.6f, strokeMm_ - 10.0f);
    float depth = 0;
    uint32_t sequence = 0;
    if (!measured(depth, sequence)) {
        const char *rows[] = {"No measured carriage", "position. Leave, home", "again, and retry."};
        message("Not available", rows, 3);
        return false;
    }
    if (farMm_ - nearMm_ < 10.0f || !driveTuning::beginSession(4000)) {
        const char *rows[] = {"The drive cannot be", "tuned here: it needs", "an OSSM HAT as the",
                              "bus's only master and", "STEP/DIR control."};
        message("Not available", rows, 5);
        return false;
    }
    for (int i = 0; i < settingCount; ++i) {
        own_[i] = driveTuning::original(settings[i].reg);
        asked_[i] = own_[i];
        if (own_[i] == 0) {
            const char *rows[] = {"The drive's settings", "could not be read."};
            message("Not available", rows, 2);
            return false;
        }
    }
    Serial.printf("DRIVELAB,session,stroke=%.1f,near=%.1f,far=%.1f,own05=%u,own07=%u,own06=%u,own18=%u\n",
                  strokeMm_, nearMm_, farMm_, own_[0], own_[1], own_[2], own_[3]);
    return true;
}

// The speed knob must read zero before the carriage moves (safety preflight).
bool Lab::knobAtZero() {
    if (pollSpeedKnobPercent() < 1.0f) return true;
    const char *rows[] = {"Turn the speed knob", "to zero to start."};
    draw("Live tune", rows, 2, -1);
    ScreenPacer pacer;
    while (pollSpeedKnobPercent() >= 1.0f) {
        if (takeInput() == Input::Leave) return false;
        pacer.wait();
    }
    return inLab();
}

// Strokes between near and far at the knob's speed. All four settings are on
// screen; a press selects the next, the encoder edits the selected one live,
// a double press puts the selected one back to the drive's own value.
void Lab::live() {
    if (!knobAtZero()) return;
    int selected = 0;
    loadDial(selected);
    syncInput();
    bool outward = true;       // the leg in progress (or next) goes out
    bool moving = false;       // a leg has been commanded and not finished
    bool held = false;         // stopped by a fault: knob back to zero first
    float legSpeed = 0;
    float legLag = 0, legAmps = 0, legPeak = 0;
    float lastLag = 0, lastAmps = 0;
    // Live: the command where it was when the drive sampled the encoder,
    // minus the encoder (positive: the carriage is nearer home than its
    // command), and the drive's own following error from 0x0C/0x0D.
    float liveLag = 0, liveFe = NAN, liveAmps = 0;
    uint32_t feAskedAt = 0, feFrameAt = 0;
    uint32_t legs = 0;
    uint32_t lastSequence = 0;
    uint32_t drawnAt = 0;
    char fault[24] = "";
    ScreenPacer pacer;
    while (inLab()) {
        // ── Input ──
        switch (takeInput()) {
            case Input::Leave: return;
            case Input::Press:
                selected = (selected + 1) % settingCount;
                loadDial(selected);
                drawnAt = 0;
                break;
            case Input::Back:
                ask(selected, own_[selected]);
                loadDial(selected);
                drawnAt = 0;
                break;
            default: break;
        }
        const long click = encoder.readEncoder();
        if (click != dial_[selected]) {
            dial_[selected] = static_cast<int32_t>(click);
            const uint16_t value = drive_tuning::liveValue(settings[selected].reg, dial_[selected], own_[selected]);
            if (value != asked_[selected]) ask(selected, value);
            drawnAt = 0;
        }

        // ── Speed and strokes ──
        const float knob = pollSpeedKnobPercent();
        if (held && knob < 1.0f) {
            held = false;
            fault[0] = 0;
            drawnAt = 0;
        }
        const float speed = held ? 0.0f : Config::Driver::maxSpeedMmPerSecond * knob / 100.0f;
        if (speed < 2.0f) {
            if (moving) {
                stop();
                moving = false;
            }
        } else if (!moving || !stepper->isRunning()) {
            if (moving) {
                // The leg ended: log it and turn round.
                ++legs;
                Serial.printf("DRIVELAB,stroke,%lu,%s,%.0f,%u,%u,%u,%u,%.2f,%.2f,%.0f\n",
                              static_cast<unsigned long>(legs), outward ? "out" : "in", legSpeed,
                              asked_[0], asked_[1], asked_[2], asked_[3], legLag, legAmps, legPeak);
                lastLag = legLag;
                lastAmps = legAmps;
                outward = !outward;
            }
            legLag = legAmps = legPeak = 0;
            legSpeed = speed;
            command(outward ? farMm_ : nearMm_, speed, accelFor(speed));
            moving = true;
        } else if (std::fabs(speed - legSpeed) > std::fmax(5.0f, 0.05f * legSpeed)) {
            // The knob moved: same target at the new speed.
            legSpeed = speed;
            command(outward ? farMm_ : nearMm_, speed, accelFor(speed));
        }

        // ── Measurements and the fault stop ──
        // Always, moving or not: a push on a standing carriage shows too.
        history_.add(millis(), commandedDepth());
        if (millis() - feAskedAt > 200) {
            feAskedAt = millis();
            requestOssmHatDriveConfigRead();
        }
        {
            int32_t counts = 0;
            uint32_t frameAt = 0;
            if (driveTuning::followingErrorCounts(counts, frameAt) && frameAt != feFrameAt) {
                feFrameAt = frameAt;
                liveFe = counts / drive_tuning::countsPerMm;
            }
        }
        float depth = 0;
        uint32_t sequence = 0, sampledAt = 0;
        if (measured(depth, sequence, &sampledAt) && sequence != lastSequence) {
            lastSequence = sequence;
            OssmHatTelemetry telemetry;
            const bool haveTelemetry = readOssmHatTelemetry(telemetry);
            float commandThen = 0;
            if (!history_.at(sampledAt, commandThen)) commandThen = commandedDepth();
            liveLag = commandThen - depth;
            const float lag = std::fabs(liveLag);
            const float amps = haveTelemetry ? telemetry.currentAmps : 0.0f;
            liveAmps = amps;
            if (moving) {
                legLag = std::fmax(legLag, lag);
                legAmps = std::fmax(legAmps, amps);
                if (haveTelemetry)
                    legPeak = std::fmax(legPeak, std::fabs(telemetry.speedRpm) * mmPerRev / 60.0f);
            }
            const uint16_t alarm = haveTelemetry ? telemetry.alarm : 0;
            if (!held && (lag > abortLagMm || amps > abortAmps || alarm)) {
                stop();
                waitStopped(2000);
                moving = false;
                held = true;
                driveTuning::restore();
                for (int i = 0; i < settingCount; ++i) asked_[i] = own_[i];
                loadDial(selected);
                if (alarm) snprintf(fault, sizeof(fault), "ALARM %u knob->0", static_cast<unsigned>(alarm));
                else if (lag > abortLagMm) snprintf(fault, sizeof(fault), "LAG %.0fmm knob->0", lag);
                else snprintf(fault, sizeof(fault), "%.1fA knob->0", amps);
                Serial.printf("DRIVELAB,stopped,lag=%.2f,amps=%.2f,alarm=%u,%u,%u,%u,%u\n", lag, amps,
                              static_cast<unsigned>(alarm), asked_[0], asked_[1], asked_[2], asked_[3]);
                ESP_LOGW(tag, "Stopped and put the drive back: %s", fault);
                drawnAt = 0;
            }
        }

        // ── Screen ──
        if (drawnAt == 0 || millis() - drawnAt > screenMs) {
            drawnAt = millis();
            if (drawnAt == 0) drawnAt = 1;
            char title[24];
            // Title: speed, and the last stroke's peak lag and current.
            snprintf(title, sizeof(title), "v%2.0f%% pk%4.1fmm %3.1fA", held ? 0.0f : knob, lastLag, lastAmps);
            char lines[5][24];
            const char *rows[5];
            for (int i = 0; i < settingCount; ++i) {
                formatSetting(i, lines[i], sizeof(lines[i]));
                rows[i] = lines[i];
            }
            if (fault[0]) snprintf(lines[4], sizeof(lines[4]), "%s", fault);
            else snprintf(lines[4], sizeof(lines[4]), "L%+5.1f F%+5.1f %4.2fA", liveLag, liveFe, liveAmps);
            rows[4] = lines[4];
            draw(title, rows, 5, selected);
        }
        pacer.wait();
    }
}

void Lab::run() {
    if (prepare() && inLab()) live();
    stop();
    waitStopped(1500);
    if (!driveTuning::endSession(2000))
        ESP_LOGE(tag, "The drive's own values were not confirmed back; homing tries again");
    if (inLab()) stateMachine->process_event(ReturnToMenu{});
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

void back() { backCount.fetch_add(1); }

}  // namespace drive_lab

#else  // Not the drive-lab build, or no serial HAT backend (the ALT board).

namespace drive_lab {
void start() {}
void press() {}
void back() {}
}  // namespace drive_lab

#endif
