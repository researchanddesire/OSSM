#include "health.h"

#include <cmath>
#include <cstdio>

#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "drive_guard_logic.h"
#include "ossm/state/error.h"
#include "ossm/state/state.h"
#include "ossm/streaming/drawn_pattern.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/driveGuard.h"
#include "services/screenPacer.h"
#include "services/tasks.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {
namespace {

TaskHandle_t healthTaskH = nullptr;

// The cool-down page's own request, besides driveGuard::Stop's values.
constexpr uintptr_t backToMenu = 0x10;

// Events are posted from a task of their own: the screen tasks that notice
// them have small stacks, and the transition draws the next page.
void postTask(void *parameter) {
    const uintptr_t what = reinterpret_cast<uintptr_t>(parameter);
    if (what == static_cast<uintptr_t>(driveGuard::Stop::Alarm)) {
        errorState.set(driveGuard::alarmText());
        stateMachine->process_event(DriveAlarm{});
    } else if (what == static_cast<uintptr_t>(driveGuard::Stop::CoolDown)) {
        // First by its own stop, which keeps the home.
        streaming::cancelDrawnPattern();
        stateMachine->process_event(ThermalStop{});
    } else if (what == backToMenu &&
               (stateMachine->is("coolDown"_s) || stateMachine->is("coolDown.idle"_s))) {
        stateMachine->process_event(ReturnToMenu{});
    }
    vTaskDelete(nullptr);
}

bool post(uintptr_t what) {
    return xTaskCreatePinnedToCore(postTask, "guardEvent", 4096, reinterpret_cast<void *>(what), 1, nullptr,
                                   Tasks::operationTaskCore) == pdPASS;
}

struct Shown {
    int tempC = -1000;
    int peakC = -1000;
    int decivolts = -1;
    int peakDecivolts = -1;
    int topMmS = -1;
    int accelPercent = -1;
    int capPercent = -1;
    uint16_t alarm = 0xFFFF;
    drive_guard::Thermal thermal = drive_guard::Thermal::Unknown;
    bool available = false;

    bool operator==(const Shown &o) const {
        return tempC == o.tempC && peakC == o.peakC && decivolts == o.decivolts &&
               peakDecivolts == o.peakDecivolts && topMmS == o.topMmS && accelPercent == o.accelPercent &&
               capPercent == o.capPercent && alarm == o.alarm && thermal == o.thermal &&
               available == o.available;
    }
};

int rounded(float value, float scale = 1.0f) {
    return std::isfinite(value) ? static_cast<int>(std::lround(value * scale)) : -1;
}

void draw(const Shown &s, const driveGuard::Status &status, bool coolDown) {
    u8g2_t *u8g2 = display.getU8g2();
    ui::clearPage(u8g2, true, true);
    u8g2_SetMaxClipWindow(u8g2);
    u8g2_SetDrawColor(u8g2, 1);
    u8g2_SetFont(u8g2, u8g2_font_helvB08_tf);
    char line[48];
    if (coolDown) {
        // What a person at the machine needs; the readings are on Motor Health.
        ui::TextPage page;
        page.title = ui::strings::coolDownTitle;
        if (s.available) {
            snprintf(line, sizeof(line), ui::strings::coolDownBody, rounded(status.resumeC), s.tempC);
            page.body = line;
        }
        page.bottomText = ui::strings::skip;
        ui::drawTextPage(u8g2, page);
        return;
    }
    u8g2_DrawUTF8(u8g2, 0, 10, "Motor Health");
    u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
    if (!s.available) {
        u8g2_DrawStr(u8g2, 0, 24, "No OSSM HAT readings");
        return;
    }
    snprintf(line, sizeof(line), "Temp %dC (peak %dC)", s.tempC, s.peakC);
    u8g2_DrawStr(u8g2, 0, 22, line);
    snprintf(line, sizeof(line), "%s: slow %dC stop %dC", drive_guard::thermalName(s.thermal),
             rounded(status.derateFromC), rounded(status.stopC));
    u8g2_DrawStr(u8g2, 0, 32, line);
    snprintf(line, sizeof(line), "Supply %d.%dV peak %d.%dV", s.decivolts / 10, s.decivolts % 10,
             s.peakDecivolts / 10, s.peakDecivolts % 10);
    u8g2_DrawStr(u8g2, 0, 42, line);
    snprintf(line, sizeof(line), "Top %dmm/s brake %d%%", s.topMmS, s.accelPercent);
    u8g2_DrawStr(u8g2, 0, 52, line);
    const drive_guard::AlarmInfo a = drive_guard::describeAlarm(s.alarm);
    if (s.alarm == 0) snprintf(line, sizeof(line), "Alarm: none  cap %d%%", s.capPercent);
    else snprintf(line, sizeof(line), "Alarm 0x%02X %s", s.alarm, a.id);
    u8g2_DrawStr(u8g2, 0, 62, line);
}

void healthTask(void *parameter) {
    const uintptr_t packed = reinterpret_cast<uintptr_t>(parameter);
    const bool coolDown = (packed & 1U) != 0;
    const uintptr_t screen = packed >> 1;
    const TaskHandle_t self = xTaskGetCurrentTaskHandle();
    auto onPage = [self, coolDown]() {
        if (self != healthTaskH) return false;
        return coolDown ? (stateMachine->is("coolDown"_s) || stateMachine->is("coolDown.idle"_s))
                        : (stateMachine->is("health"_s) || stateMachine->is("health.idle"_s));
    };
    showHeaderIcons = false;
    Shown shown;
    ScreenPacer pacer;
    uint32_t coolSince = 0;
    while (onPage()) {
        displayStats::loop();
        const auto status = driveGuard::status();
        Shown wanted;
        wanted.available = status.available;
        wanted.tempC = rounded(status.temperatureC);
        wanted.peakC = rounded(status.peakC);
        wanted.decivolts = rounded(status.settledVolts, 10.0f);
        wanted.peakDecivolts = rounded(status.maxPeakVolts, 10.0f);
        // What a move may use: the supply's reach and the heat's share.
        wanted.topMmS = rounded(std::fmin(status.supplyTopMmS, status.maxMmS * status.thermalSpeedShare));
        wanted.accelPercent = rounded(status.accelShare, 100.0f);
        wanted.capPercent = status.capPercent;
        wanted.alarm = status.alarm;
        wanted.thermal = status.thermal;
        if (!(wanted == shown) && xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            if (onPage() && ownsScreen(screen)) {
                draw(wanted, status, coolDown);
                flushDisplay();
                shown = wanted;
            }
            xSemaphoreGive(displayMutex);
        }
        // Cooled: back to the menu after the reading has held for a second.
        if (coolDown && status.available && !driveGuard::hot()) {
            if (coolSince == 0) coolSince = millis() | 1U;
            else if (millis() - coolSince > 1000 && onPage() && post(backToMenu)) {
                break;
            }
        } else {
            coolSince = 0;
        }
        pacer.wait();
    }
    healthTaskH = nullptr;
    vTaskDelete(nullptr);
}

}  // namespace

void drawHealth(bool coolDown) {
    const uintptr_t screen = claimScreen();
    const uintptr_t packed = (screen << 1) | (coolDown ? 1U : 0U);
    if (xTaskCreatePinnedToCore(healthTask, "healthPage", 3 * configMINIMAL_STACK_SIZE,
                                reinterpret_cast<void *>(packed), 1, &healthTaskH,
                                Tasks::operationTaskCore) != pdPASS)
        healthTaskH = nullptr;
}

bool endPlayForDriveGuard() {
    const driveGuard::Stop stop = driveGuard::takeStop();
    if (stop == driveGuard::Stop::None) return false;
    Serial.printf("RAD_DRIVE_GUARD_END_PLAY cause=%s\n", stop == driveGuard::Stop::Alarm ? "alarm" : "hot");
    if (!post(static_cast<uintptr_t>(stop))) {
        // No room for the task: ask again on the next pass.
        Serial.println("RAD_DRIVE_GUARD_END_PLAY_RETRY");
        driveGuard::putBackStop(stop);
        return false;
    }
    return true;
}

}  // namespace pages
