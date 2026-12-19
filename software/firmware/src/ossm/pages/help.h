#ifndef OSSM_PAGES_HELP_H
#define OSSM_PAGES_HELP_H

namespace pages {

/**
 * Draw the help page with QR code linking to documentation
 */
void drawHelp();

/**
 * Draw the help page reached from the error page. Its click restarts the
 * OSSM, and the footer says so.
 */
void drawErrorHelp();

}  // namespace pages

#endif  // OSSM_PAGES_HELP_H
