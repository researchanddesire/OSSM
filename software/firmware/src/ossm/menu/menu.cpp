#include "menu.h"
#include "services/ossmHealth.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <WiFi.h>

#include "constants/Menu.h"
#include "homed_mode_note.h"
#include "ossm/homing/homing.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "ossm/streaming/saved_pattern.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/screenPacer.h"
#include "services/encoder.h"
#include "services/boardSupply.h"
#include "services/forceLimit.h"
#include "ossm/ramp_test/ramp_test.h"
#include "services/communication/ble_pairing.h"
#include "services/communication/pattern_sync.h"
#include "services/radHil.h"
#include "services/tasks.h"
#include "ui.h"
#include "components/HeaderBar.h"

namespace sml = boost::sml;
using namespace sml;

namespace menu {

// Draws "Homing done" with the mode's name and "Click to start" (caller holds
// the display mutex). Out of line so the emulator can mark the page.
__attribute__((noinline)) void drawHomedPage(Menu mode) {
    ui::TextPage page = ui::pages::homedModePage;
    page.subtitle = menuStrings[mode];
    ui::drawTextPage(display.getU8g2(), page);
}

namespace {
constexpr int clicksPerRow = 3;
// The Drive Tuning Lab is offered only on development builds, beside Warm Up
// Mode (both need an OSSM HAT).
#ifdef OSSM_DRIVE_LAB
constexpr bool driveLabBuild = true;
#else
constexpr bool driveLabBuild = false;
#endif
constexpr int back = -1;
std::atomic<int> highlightedSlot{back};
std::atomic<bool> writeFailed{false};
homed_mode_note::Note homedModeNote;
// The mode the next main menu names on its "Homing done" page, taken from the
// note when the menu opens.
std::atomic<int> homedMode{homed_mode_note::none};

bool ownsMenu(bool chooser, TaskHandle_t task) {
    if (task != Tasks::drawMenuTaskH) return false;
    return chooser ? stateMachine->is("savedPatterns.idle"_s)
                   : stateMachine->is("menu"_s) || stateMachine->is("menu.idle"_s);
}

// The task's parameter: its screen claim, with the chooser flag in bit 0.
void *menuContext(bool chooser) {
    return reinterpret_cast<void *>((static_cast<uintptr_t>(claimScreen()) << 1) |
                                    (chooser ? 1u : 0u));
}

// Home screen header, top left: a lightning bolt and the motor supply the
// board reads, to one decimal (Alex, 2026-12-15). Nothing on a board
// without the supply divider.
void drawSupplyBadge(u8g2_t *u8g2, float volts) {
    if (!std::isfinite(volts)) return;
    // A lightning bolt (Alex, 2026-12-15).
    static const uint8_t bolt[] = {0x30, 0x18, 0x0c, 0x3e, 0x18, 0x0c, 0x06, 0x02};
    u8g2_SetMaxClipWindow(u8g2);
    u8g2_SetDrawColor(u8g2, 0);
    u8g2_DrawBox(u8g2, 0, 0, 40, ui::HEADER_HEIGHT);
    u8g2_SetDrawColor(u8g2, 1);
    u8g2_DrawXBM(u8g2, 0, 0, 8, 8, bolt);
    char text[16];
    // Whole numbers: "%.1f" takes about 1 KB of this task's small stack.
    const int decivolts = static_cast<int>(std::lround(volts * 10.0f));
    snprintf(text, sizeof(text), "%d.%dV", decivolts / 10, decivolts % 10);
    u8g2_SetFont(u8g2, ui::Font::header);
    u8g2_DrawStr(u8g2, 10, ui::HEADER_HEIGHT, text);
}

// The badge's value: the reading rounded to 0.1 V, so a redraw follows a
// change the badge shows. NAN without a reading.
float shownSupplyVolts() {
    const float volts = boardSupply::volts();
    return std::isfinite(volts) ? std::round(volts * 10.0f) / 10.0f : NAN;
}

void drawMenuTask(void *context) {
    const auto packed = reinterpret_cast<uintptr_t>(context);
    const bool chooser = (packed & 1u) != 0;
    const uint32_t screen = static_cast<uint32_t>(packed >> 1);
    const auto task = xTaskGetCurrentTaskHandle();
    if (!ownsMenu(chooser, task)) {
        vTaskDelete(nullptr);
        return;
    }

    // The catalog can only change in the main menu. Keep a small name snapshot
    // for the chooser, with one explicit Back row and no waveform copies.
    char labels[streaming::patternSlotCount][streaming::maxPatternNameBytes + 5]{};
    const char *rows[streaming::patternSlotCount + 1]{};
    int slotForRow[streaming::patternSlotCount + 1]{};
    // Main menu rows: Warm Up Mode appears once an OSSM HAT answers.
    Menu options[Menu::NUM_OPTIONS]{};
    const char *optionRows[Menu::NUM_OPTIONS]{};
    bool warmUp = !chooser && forceLimit::available();
    int count = mainMenuOptions(warmUp, hat_features::image, options, ble_pairing::required(), driveLabBuild,
                                ramp_test::offered());
    bool knobPoints = play_controls::knobSetsPoints();
    for (int index = 0; index < count; ++index) optionRows[index] = menuLabel(options[index], knobPoints);
    // Written only when the highlighted entry is not shown (Warm Up Mode
    // without an OSSM HAT): writing the value back raced a remote's choice.
    const Menu highlighted = menuState.currentOption;
    int row = menuRowOf(highlighted, options, count);
    if (!chooser && options[row] != highlighted) menuState.currentOption = options[row];
    if (chooser) {
        const auto catalog = streaming::getPatternCatalog();
        count = 0;
        row = 0;
        for (int slot = 0; slot < streaming::patternSlotCount; ++slot) {
            if (!catalog.slots[slot].periodMs) continue;
            const bool selected = slot == catalog.selected;
            std::snprintf(labels[count], sizeof(labels[count]), "%c%c %s", selected ? '*' : ' ',
                          '1' + slot, catalog.slots[slot].name);
            if (selected) row = count;
            rows[count] = labels[count];
            slotForRow[count++] = slot;
        }
        rows[count] = count ? "Back" : "No saved patterns";
        slotForRow[count++] = back;
    }
    if (!ownsMenu(chooser, task)) {
        vTaskDelete(nullptr);
        return;
    }
    encoder.setBoundaries(0, clicksPerRow * count - 1, true);
    encoder.setAcceleration(0);
    encoder.setEncoderValue(row * clicksPerRow);
    showHeaderIcons = true;
    bool redraw = true;
    bool showedFailure = false;
    uint32_t lastClick = encoderClick.snapshot();
    wl_status_t wifi = WL_IDLE_STATUS;
    float badgeVolts = NAN;

    // "Homing done" stands in for the list until the menu is left or the
    // dial turns. Its click is the menu's own press on the highlighted mode.
    int homedFor = chooser ? homed_mode_note::none : homedMode.exchange(homed_mode_note::none);
    if (homedFor != homed_mode_note::none && options[row] != static_cast<Menu>(homedFor))
        homedFor = homed_mode_note::none;

    bool firstPass = true;
    uint32_t referenceCheckedAt = millis();
    ScreenPacer pacer;
    while (ownsMenu(chooser, task)) {
        displayStats::loop();
        if (!chooser) radHilProgress(stateMachine->is("menu.idle"_s));
        // Report this loop's own progress: a heartbeat from another task
        // alone must not hide a frozen menu task.
        if (!chooser && !firstPass && stateMachine->is("menu.idle"_s)) {
            ossmHealthMenuProgress();
            patternSyncMenuProgress();
        }
        firstPass = false;
        // A machine that lost its measured home while it sat in the menu
        // says so at once (`homed` over Bluetooth and in the heartbeat)
        // instead of at the next mode request. Nothing moves: the home is
        // only marked as gone.
        if (!chooser && static_cast<uint32_t>(millis() - referenceCheckedAt) >= 250) {
            referenceCheckedAt = millis();
            homing::dropHomeIfReferenceLost(!stateMachine->is("menu.idle"_s));
        }
        const auto click = encoderClick.snapshot();
        if (!chooser && warmUp != forceLimit::available() && encoderClick.unchangedAndIdle(click)) {
            // The HAT answered (or stopped answering) while the menu is open.
            const Menu selected = options[row];
            warmUp = !warmUp;
            count = mainMenuOptions(warmUp, hat_features::image, options, ble_pairing::required(), driveLabBuild,
                                    ramp_test::offered());
            for (int index = 0; index < count; ++index) optionRows[index] = menuLabel(options[index], knobPoints);
            row = menuRowOf(selected, options, count);
            menuState.currentOption = options[row];
            encoder.setBoundaries(0, clicksPerRow * count - 1, true);
            encoder.setEncoderValue(row * clicksPerRow);
            redraw = true;
        }
        if (!chooser && knobPoints != play_controls::knobSetsPoints()) {
            // The press on Knob Choice stays in the menu: only its name changes.
            knobPoints = !knobPoints;
            for (int index = 0; index < count; ++index) optionRows[index] = menuLabel(options[index], knobPoints);
            redraw = true;
        }
        if (!chooser) {
            const float volts = shownSupplyVolts();
            const bool changed = std::isfinite(volts) != std::isfinite(badgeVolts) ||
                                 (std::isfinite(volts) && volts != badgeVolts);
            if (changed) {
                badgeVolts = volts;
                redraw = true;
            }
        }
        const auto currentWifi = WiFiClass::status();
        redraw |= wifi != currentWifi;
        wifi = currentWifi;
        if (encoderClick.unchangedAndIdle(click) && ownsMenu(chooser, task)) {
            if (click != lastClick) {
                encoder.setEncoderValue(row * clicksPerRow);
                lastClick = click;
            }
            if (homedFor != homed_mode_note::none &&
                (encoder.readEncoder() != row * clicksPerRow ||
                 options[row] != menuState.currentOption || !calibration.isHomed)) {
                // The dial turned, a remote moved the highlight or the home
                // was dropped: back to the list, on the same row.
                homedFor = homed_mode_note::none;
                encoder.setEncoderValue(row * clicksPerRow);
                redraw = true;
            }
            const int candidate = encoder.readEncoder() / clicksPerRow;
            if (candidate >= 0 && candidate < count && candidate != row &&
                encoderClick.unchangedAndIdle(click) && ownsMenu(chooser, task)) {
                row = candidate;
                redraw = true;
                if (!chooser) menuState.currentOption = options[row];
                writeFailed = false;
            }
        }
        const bool failed = chooser && writeFailed.load();
        redraw |= failed != showedFailure;
        if (redraw && xSemaphoreTake(displayMutex, 100) == pdTRUE) {
            if (ownsMenu(chooser, task) && ownsScreen(screen)) {
                if (chooser) highlightedSlot = slotForRow[row];
                const char *const *items = chooser ? rows : optionRows;
                const char *retry[] = {"Save failed - retry"};
                showedFailure = failed;
                if (homedFor != homed_mode_note::none) {
                    drawHomedPage(static_cast<Menu>(homedFor));
                } else {
                    ui::MenuData data{failed ? retry : items, failed ? 1 : count, failed ? 0 : row};
                    ui::drawMenu(display.getU8g2(), data);
                    if (!chooser) drawSupplyBadge(display.getU8g2(), badgeVolts);
                }
                flushDisplay();
                redraw = false;
            }
            xSemaphoreGive(displayMutex);
        }
        pacer.wait();
    }
    vTaskDelete(nullptr);
}
}  // namespace

void noteModeHoming(int mode, bool onDevice) { homedModeNote.request(mode, onDevice); }

void drawMenu() {
    // Used once: a homing that completed for the highlighted mode chosen on
    // the device. Stopped, failed and remote homings give the plain list.
    homedMode = homedModeNote.take(calibration.isHomed,
                                   static_cast<int>(menuState.currentOption));
    // 3,072 B: the menu used 1,884 of 3,840 B (Test Rig, 2026-12-12). The saved
    // patterns list below keeps its size: it was not measured.
    xTaskCreate(drawMenuTask, "drawMenuTask", 4 * configMINIMAL_STACK_SIZE, menuContext(false),
                1, &Tasks::drawMenuTaskH);
}

void drawSavedPatterns() {
    highlightedSlot = back;
    writeFailed = false;
    xTaskCreate(drawMenuTask, "savedPatterns", 5 * configMINIMAL_STACK_SIZE, menuContext(true),
                1, &Tasks::drawMenuTaskH);
}

bool confirmSavedPattern() {
    const int slot = highlightedSlot.load();
    if (slot == back) return true;
    bool stored = false;
    streaming::selectPatternInMenu({slot, stored});
    writeFailed = !stored;
    if (stored) menuState.currentOption = Menu::Streaming;
    return stored;
}
}  // namespace menu
