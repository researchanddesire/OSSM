#ifndef OSSM_PAGES_STIFFNESS_H
#define OSSM_PAGES_STIFFNESS_H

namespace pages {

// The Stiffness page (menu, under Warm Up Mode): turn to set 0-100 (100 =
// the drive's own gains), press to go back to the menu, which stores it. The
// page shows what each of the three loop settings will be against the
// drive's own value, and whether this machine can apply it at all
// (services/stiffness.h).
void drawStiffness();

}  // namespace pages

#endif  // OSSM_PAGES_STIFFNESS_H
