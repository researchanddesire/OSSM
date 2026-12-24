#include "stiffness.h"

#include <cstdio>
#include <cstring>
#include <new>

#include "components/HeaderBar.h"
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/driveTuning.h"
#include "services/encoder.h"
#include "services/motorSafety.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/stiffness.h"
#include "services/tasks.h"
#include "stiffness_logic.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {
namespace {

TaskHandle_t stiffnessTaskH = nullptr;

struct Start {
    uint32_t screen;
    uint64_t revision;
};

// What the bottom line says about the live feel.
enum class Live : uint8_t { Off, Holding, Waiting, Applied, Failed };

struct Shown {
    int percent = -1;
    bool available = false;
    Live live = Live::Off;
    stiffness::Gains own;
    stiffness::Gains target;
    stiffness::Gains applied;

    bool operator==(const Shown &other) const {
        return percent == other.percent && available == other.available && live == other.live &&
               own == other.own && target == other.target && applied == other.applied;
    }
};

// The page holds the carriage where homing left it, with the motor on, so
// each change can be felt by hand at once: the same entry as Streaming
// (native frame, normal DIR) and the same safety ownership.
bool holdCarriage(uint64_t revision) {
    if (!motorSafetyEventCurrent(revision)) return false;
    if (!motorSafetyBeginNormalOperation(revision)) {
        stateMachine->process_event(MotorSafetyFault{revision});
        return false;
    }
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!motorSafetyEventCurrent(revision) || !enableMotorOutputs()) {
        stateMachine->process_event(MotorSafetyFault{revision});
        return false;
    }
    return true;
}

Live liveOf(const stiffness::Status &status, bool holding) {
    if (!holding) return Live::Off;
    if (status.failed) return Live::Failed;
    if (status.pending) return Live::Waiting;
    if (status.session) return Live::Applied;
    return Live::Holding;
}

// The drive's own gains: on record during a session, otherwise what the
// drive holds now (in the menu the drive's own values are back).
stiffness::Gains ownGains(const stiffness::Status &status) {
    if (status.own.known()) return status.own;
    stiffness::Gains own;
    own.position = driveTuning::current(drive_tuning::positionGainRegister);
    own.speed = driveTuning::current(drive_tuning::speedGainRegister);
    own.integral = driveTuning::current(drive_tuning::speedIntegralRegister);
    return own;
}

void draw(const Shown &shown) {
    u8g2_t *u8g2 = display.getU8g2();
    ui::clearPage(u8g2, true, true);
    u8g2_SetMaxClipWindow(u8g2);
    u8g2_SetDrawColor(u8g2, 1);
    u8g2_SetFont(u8g2, u8g2_font_helvB08_tf);
    char line[32];
    snprintf(line, sizeof(line), "Stiffness: %d%%", shown.percent);
    u8g2_DrawUTF8(u8g2, 0, 10, line);
    // The setting as a bar: soft on the left, the drive's own on the right.
    u8g2_DrawFrame(u8g2, 0, 14, 128, 7);
    u8g2_DrawBox(u8g2, 1, 15, (126 * shown.percent) / 100, 5);
    u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(u8g2, 0, 30, "Soft");
    u8g2_DrawStr(u8g2, 128 - 6 * 9, 30, "Own(firm)");
    // The header line's right end: whether the drive has it now.
    const char *live = nullptr;
    switch (shown.live) {
        case Live::Holding: live = "feel"; break;
        case Live::Waiting: live = "..."; break;
        case Live::Applied: live = "live"; break;
        case Live::Failed: live = "fail"; break;
        case Live::Off: break;
    }
    if (live != nullptr) u8g2_DrawStr(u8g2, 128 - 6 * static_cast<int>(strlen(live)), 9, live);
    if (!shown.available) {
        u8g2_DrawStr(u8g2, 0, 42, "Needs an OSSM HAT as");
        u8g2_DrawStr(u8g2, 0, 52, "only bus master and");
        u8g2_DrawStr(u8g2, 0, 62, "STEP/DIR: kept only");
        return;
    }
    if (!shown.own.known()) {
        u8g2_DrawStr(u8g2, 0, 42, "Reading the drive...");
    } else {
        // Each register: the value the drive holds now (live) or that play
        // will use / the drive's own.
        const bool live = shown.live == Live::Applied || shown.live == Live::Waiting;
        const stiffness::Gains &now = live ? shown.applied : shown.target;
        snprintf(line, sizeof(line), "Pos 07 %5u/%u", now.position, shown.own.position);
        u8g2_DrawStr(u8g2, 0, 41, line);
        snprintf(line, sizeof(line), "Spd 05 %5u/%u", now.speed, shown.own.speed);
        u8g2_DrawStr(u8g2, 0, 51, line);
        snprintf(line, sizeof(line), "Int 06 %5u/%u", now.integral, shown.own.integral);
        u8g2_DrawStr(u8g2, 0, 61, line);
    }
}

void stiffnessTask(void *parameter) {
    const Start start = *static_cast<Start *>(parameter);
    delete static_cast<Start *>(parameter);
    const uint32_t screen = start.screen;
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    auto onPage = [self, &start]() {
        return self == stiffnessTaskH && motorSafetyEventCurrent(start.revision) &&
               (stateMachine->is("stiffness"_s) || stateMachine->is("stiffness.idle"_s));
    };
    // Live feel only where the setting can be written at all; the state
    // machine sends this page through homing first.
    bool holding = false;
    if (stiffness::available() && calibration.isHomed) {
        holding = holdCarriage(start.revision);
        if (holding && onPage()) {
            stiffness::preview(true);
            Serial.printf("STIFFNESS,preview,percent=%d\n", stiffness::percent());
        }
    }
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    encoder.setEncoderValue(stiffness::percent());
    uint32_t lastClick = encoderClick.snapshot();
    showHeaderIcons = false;
    Shown shown;
    ScreenPacer pacer;
    while (onPage()) {
        displayStats::loop();
        const uint32_t click = encoderClick.snapshot();
        if (encoderClick.unchangedAndIdle(click) && click == lastClick) {
            const int value = stiffness::clampPercent(static_cast<float>(encoder.readEncoder()));
            if (encoderClick.unchangedAndIdle(click) && onPage() && value != stiffness::percent())
                stiffness::setPercent(value, false);
        } else {
            lastClick = click;
        }
        const auto status = stiffness::status();
        Shown wanted;
        wanted.percent = status.percent;
        wanted.available = status.available;
        wanted.own = ownGains(status);
        wanted.target = stiffness::gainsFor(status.percent, wanted.own);
        wanted.applied = status.applied.known() ? status.applied : wanted.own;
        wanted.live = liveOf(status, holding);
        // A remote changed it while the page is open: the knob follows.
        if (wanted.percent != shown.percent && shown.percent >= 0 &&
            wanted.percent != stiffness::clampPercent(static_cast<float>(encoder.readEncoder())))
            encoder.setEncoderValue(wanted.percent);
        if (!(wanted == shown) && xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            if (onPage() && ownsScreen(screen)) {
                draw(wanted);
                flushDisplay();
                shown = wanted;
            }
            xSemaphoreGive(displayMutex);
        }
        pacer.wait();
    }
    stiffnessTaskH = nullptr;
    vTaskDelete(nullptr);
}

}  // namespace

void drawStiffness() {
    auto *start = new (std::nothrow) Start{claimScreen(), getMotorSafetyStatus().controlRevision};
    if (start == nullptr) return;
    // Room for the motor-safety entry as well as the page.
    if (xTaskCreatePinnedToCore(stiffnessTask, "stiffnessPage", 4096, start, 1, &stiffnessTaskH,
                                Tasks::operationTaskCore) != pdPASS) {
        stiffnessTaskH = nullptr;
        delete start;
    }
}

}  // namespace pages
