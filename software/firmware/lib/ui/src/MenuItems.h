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
    NUM_OPTIONS
};

static const char* menuStrings[Menu::NUM_OPTIONS] = {
    ui::strings::simplePenetration, ui::strings::strokeEngine,
    ui::strings::streaming,         ui::strings::pairing,
    ui::strings::update,            ui::strings::wifiSetup,
    ui::strings::helpTitle,         ui::strings::restart,
    ui::strings::savedPatterns,     ui::strings::warmUp,
};

// The main menu's rows, top to bottom. Warm Up Mode sits under Stroke Engine
// and only on a machine that can limit force. Returns the row count.
inline int visibleMenuOptions(bool warmUp, Menu out[Menu::NUM_OPTIONS]) {
    int count = 0;
    for (int option = 0; option < Menu::NUM_OPTIONS; ++option) {
        if (option == Menu::WarmUp) continue;
        out[count++] = static_cast<Menu>(option);
        if (option == Menu::StrokeEngine && warmUp) out[count++] = Menu::WarmUp;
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
