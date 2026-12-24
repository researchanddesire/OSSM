#ifndef OSSM_PAGES_ERROR_H
#define OSSM_PAGES_ERROR_H

namespace pages {

/**
 * Draw the error page with error message
 * Also stops the stepper motor for safety
 */
void drawError();

// After a restart that nobody asked for (services/restartRest.h): the rod
// rests until the OSSM's own button is pressed (machine.h, menu.restarted).
void drawRestarted();

}  // namespace pages

#endif  // OSSM_PAGES_ERROR_H
