#ifndef OSSM_MENU_MENU_H
#define OSSM_MENU_MENU_H

namespace menu {

/**
 * Draw and run the main menu
 * Handles encoder input for menu navigation
 */
void drawMenu();
// A mode chosen on the OSSM's own button has to home first (#3456): the menu
// that follows a completed homing says "Homing done" and names it.
void noteModeHoming(int mode, bool onDevice);
struct WiredPatternChoice {};
void drawSavedPatterns();
bool confirmSavedPattern();

}  // namespace menu

#endif  // OSSM_MENU_MENU_H
