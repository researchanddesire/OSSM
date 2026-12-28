#ifndef UI_MENU_ITEMS_H
#define UI_MENU_ITEMS_H

#include "Strings.h"

enum Menu {
    SimplePenetration,
    StrokeEngine,
    Streaming,
    Pairing,
    UpdateOSSM,
    WiFiSetup,
    Help,
    Restart,
    SavedPatterns,
    // Offered only when an OSSM HAT answers. Appended: the values above are
    // also sent over BLE.
    WarmUp,
    // Offered only on builds that need Bluetooth pairing (shown under Wi-Fi
    // Setup).
    BluetoothPairing,
    ForgetBluetooth,
    // Offered only on development builds (OSSM_DRIVE_LAB) with an OSSM HAT
    // (shown under Help).
    DriveLab,
    // Offered only when an OSSM HAT answers (shown under Warm Up Mode).
    Stiffness,
    // Offered only when an OSSM HAT answers (shown under Help): temperature,
    // supply and alarms (services/driveGuard.h).
    MotorHealth,
    // Offered only when an OSSM HAT answers (shown under Stiffness):
    // constant-pressure hold and grind (src/ossm/pressure_hold).
    PressureHold,
    // Offered only when an OSSM HAT answers (shown under Pressure Hold):
    // record a stroke by moving the rod by hand (src/ossm/teach).
    Teach,
    // Offered only when an OSSM HAT answers (shown under Teach by Hand):
    // set Depth by touching the body (src/ossm/find_depth).
    FindDepth,
    // Tuning-test builds only (-D OSSM_TUNING_TESTS), with an OSSM HAT:
    // src/ossm/ramp_test. Shown under Warm Up Mode.
    RampTest,
    // Offered with Warm Up Mode (an OSSM HAT answers), under Get Help: the
    // belt tension test (src/ossm/belt_tension).
    BeltTension,
    // Every board, under Get Help (after Belt Tension when that is shown):
    // full-torque step scan past the rear stop (src/ossm/belt_tension).
    TensionTestSimple,
    // Every board, under Streaming: whether the knob sets Depth and Stroke or
    // the nearest and the deepest point in play (docs/stroke-points.md). A
    // press changes it and stays in the menu.
    KnobChoice,
    NUM_OPTIONS
};

static const char* menuStrings[Menu::NUM_OPTIONS] = {
    ui::strings::simplePenetration, ui::strings::strokeEngine,
    ui::strings::streaming,         ui::strings::pairing,
    ui::strings::update,            ui::strings::wifiSetup,
    ui::strings::helpTitle,         ui::strings::restart,
    ui::strings::savedPatterns,     ui::strings::warmUp,
    ui::strings::bluetoothPairing,  ui::strings::forgetBluetooth,
    ui::strings::driveLab,          ui::strings::stiffness,
    ui::strings::motorHealth,       ui::strings::pressureHold,
    ui::strings::teach,             ui::strings::findDepth,
    ui::strings::rampTest,          ui::strings::beltTension,
    ui::strings::tensionTestSimple, ui::strings::knobDepthStroke,
};

// The row's name. Knob Choice says what the knob sets now.
inline const char* menuLabel(Menu option, bool knobSetsPoints) {
    return option == Menu::KnobChoice && knobSetsPoints ? ui::strings::knobPoints : menuStrings[option];
}

// The main menu's rows, top to bottom. Warm Up Mode sits under Stroke Engine
// and only on a machine that can limit force; the Bluetooth rows sit under
// Wi-Fi Setup and only on builds that pair; the Drive Tuning Lab sits under
// Help and only on development builds with an OSSM HAT; Stiffness sits under
// Warm Up Mode, on a machine with an OSSM HAT; Motor Health sits under
// Help, on a machine with an OSSM HAT; Pressure Hold sits under Stiffness,
// on a machine with an OSSM HAT; Teach by Hand sits under Pressure Hold, on
// a machine with an OSSM HAT; Find Depth sits under Teach by Hand, on a
// machine with an OSSM HAT; Ramp Test follows Warm Up Mode only on
// tuning-test builds. The belt tension test sits under Help, on the same
// machines as Warm Up Mode, followed on every board by the simple tension
// test. Knob Choice sits under Streaming on every board. Returns the row
// count.
inline int visibleMenuOptions(bool warmUp, Menu out[Menu::NUM_OPTIONS],
                              bool bluetooth = false, bool driveLab = false,
                              bool stiffness = false, bool health = false,
                              bool pressure = false, bool teach = false,
                              bool findDepth = false, bool rampTest = false) {
    int count = 0;
    for (int option = 0; option < Menu::NUM_OPTIONS; ++option) {
        if (option == Menu::WarmUp || option == Menu::BluetoothPairing ||
            option == Menu::ForgetBluetooth || option == Menu::DriveLab ||
            option == Menu::Stiffness || option == Menu::MotorHealth ||
            option == Menu::PressureHold || option == Menu::Teach ||
            option == Menu::FindDepth || option == Menu::RampTest ||
            option == Menu::BeltTension || option == Menu::TensionTestSimple ||
            option == Menu::KnobChoice)
            continue;
        out[count++] = static_cast<Menu>(option);
        if (option == Menu::Streaming) out[count++] = Menu::KnobChoice;
        if (option == Menu::Help && health) out[count++] = Menu::MotorHealth;
        if (option == Menu::Help && driveLab) out[count++] = Menu::DriveLab;
        if (option == Menu::StrokeEngine && warmUp) out[count++] = Menu::WarmUp;
        if (option == Menu::StrokeEngine && rampTest) out[count++] = Menu::RampTest;
        if (option == Menu::StrokeEngine && stiffness) out[count++] = Menu::Stiffness;
        if (option == Menu::StrokeEngine && pressure) out[count++] = Menu::PressureHold;
        if (option == Menu::StrokeEngine && teach) out[count++] = Menu::Teach;
        if (option == Menu::StrokeEngine && findDepth) out[count++] = Menu::FindDepth;
        if (option == Menu::Help && warmUp) out[count++] = Menu::BeltTension;
        if (option == Menu::Help) out[count++] = Menu::TensionTestSimple;
        if (option == Menu::WiFiSetup && bluetooth) {
            out[count++] = Menu::BluetoothPairing;
            out[count++] = Menu::ForgetBluetooth;
        }
    }
    return count;
}

// Row that shows `option`; the first row when it is not offered.
inline int menuRowOf(Menu option, const Menu rows[], int count) {
    for (int row = 0; row < count; ++row)
        if (rows[row] == option) return row;
    return 0;
}

#endif  // UI_MENU_ITEMS_H
