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
// Homing after leaving a tension test in which the belt slipped.
void drawBeltRehoming();

}  // namespace pages

#endif  // OSSM_PAGES_ERROR_H
