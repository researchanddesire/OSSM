#ifndef OSSM_PAGES_ERROR_H
#define OSSM_PAGES_ERROR_H

namespace pages {

/**
 * Draw the error page with error message
 * Also stops the stepper motor for safety
 */
void drawError();

/**
 * Belt slip alert after a homing run that stopped on a skipping belt.
 * A press opens Tension Test Simple (machine.h).
 */
void drawBeltSlipAlert();
// After leaving a tension test in which the belt slipped: the OSSM has to
// home, and its own button starts that (machine.h, menu.beltSlipped).
void drawBeltSlipped();
// After a restart that nobody asked for (services/restartRest.h), or a crash of
// a version that is new here (services/newVersion.h): the rod rests until the
// OSSM's own button is pressed (machine.h, menu.restarted).
void drawRestarted();
// The homing that the page after a belt slip starts.
void drawBeltRehoming();
// Non-blocking: shown in place of the homing page while the board reads
// its motor supply under boardSupply::lowVolts.
void drawLowSupply();
// The Error page on the screen offers to go on without the servo's readings:
// its press restarts the OSSM once without the HAT (Alex, 2026-12-15). Only
// after the servo stopped answering this board, never for another fault.
bool withoutHatOffered();
// Called by the header task every pass (freshReading after each 5 s supply
// read): keeps the Low Power page's reading current, swaps it for a short
// Power Good page once the supply recovers, then returns to the homing page.
void tickSupplyPages(bool freshReading);

}  // namespace pages

#endif  // OSSM_PAGES_ERROR_H
