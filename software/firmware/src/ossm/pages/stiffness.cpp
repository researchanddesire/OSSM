#include "stiffness.h"

#include <cstdio>

#include "components/HeaderBar.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/driveTuning.h"
#include "services/encoder.h"
#include "services/screenPacer.h"
#include "services/stiffness.h"
#include "services/tasks.h"
#include "stiffness_logic.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {
namespace {

TaskHandle_t stiffnessTaskH = nullptr;

struct Shown {
    int percent = -1;
    bool available = false;
    stiffness::Gains own;
    stiffness::Gains target;

    bool operator==(const Shown &other) const {
        return percent == other.percent && available == other.available && own == other.own &&
               target == other.target;
    }
};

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
    if (!shown.available) {
        u8g2_DrawStr(u8g2, 0, 42, "Needs an OSSM HAT as");
        u8g2_DrawStr(u8g2, 0, 52, "only bus master and");
        u8g2_DrawStr(u8g2, 0, 62, "STEP/DIR: kept only");
        return;
    }
    if (!shown.own.known()) {
        u8g2_DrawStr(u8g2, 0, 42, "Reading the drive...");
    } else {
        // Each register: the value play will use / the drive's own.
        snprintf(line, sizeof(line), "Pos 07 %5u/%u", shown.target.position, shown.own.position);
        u8g2_DrawStr(u8g2, 0, 41, line);
        snprintf(line, sizeof(line), "Spd 05 %5u/%u", shown.target.speed, shown.own.speed);
        u8g2_DrawStr(u8g2, 0, 51, line);
        snprintf(line, sizeof(line), "Int 06 %5u/%u", shown.target.integral, shown.own.integral);
        u8g2_DrawStr(u8g2, 0, 61, line);
    }
}

void stiffnessTask(void *parameter) {
    const uint32_t screen = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(parameter));
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    auto onPage = [self]() {
        return self == stiffnessTaskH &&
               (stateMachine->is("stiffness"_s) || stateMachine->is("stiffness.idle"_s));
    };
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
    const uintptr_t screen = claimScreen();
    if (xTaskCreate(stiffnessTask, "stiffnessPage", 3 * configMINIMAL_STACK_SIZE,
                    reinterpret_cast<void *>(screen), 1, &stiffnessTaskH) != pdPASS)
        stiffnessTaskH = nullptr;
}

}  // namespace pages
