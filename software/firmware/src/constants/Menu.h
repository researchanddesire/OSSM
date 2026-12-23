#ifndef OSSM_SOFTWARE_MENU_H
#define OSSM_SOFTWARE_MENU_H

#include "MenuItems.h"
#include "hat_features.h"

// The main menu's rows in an image that offers `features`, on a machine with
// (`hat`) or without an OSSM HAT. Returns the row count.
inline int mainMenuOptions(bool hat, const hat_features::Features &features, Menu out[Menu::NUM_OPTIONS],
                           bool bluetooth, bool driveLab, bool rampTest) {
    return visibleMenuOptions(hat, out, bluetooth, hat && driveLab, hat && features.stiffness, hat,
                              hat && features.pressureHold, hat && features.teachByHand,
                              hat && features.findDepth, hat && rampTest);
}

#endif  // OSSM_SOFTWARE_MENU_H
