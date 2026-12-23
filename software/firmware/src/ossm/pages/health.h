#ifndef OSSM_PAGES_HEALTH_H
#define OSSM_PAGES_HEALTH_H

namespace pages {

// Motor Health (menu, under Help, with an OSSM HAT): the servo's
// temperature, supply, alarm and what the drive guard is doing about them
// (services/driveGuard.h). Press to go back. With `coolDown` it is the
// cool-down page play ends on when the motor is too hot: how hot it is and
// how cool it has to be. It goes back to the menu by itself once the motor
// has cooled to the resume temperature (or on a press).
void drawHealth(bool coolDown);

// From a play mode's screen task (play controls, pattern controls): ends
// play when the drive guard asks (a halting alarm: the error page with its
// message; too hot: the cool-down page). True when it did.
bool endPlayForDriveGuard();

}  // namespace pages

#endif  // OSSM_PAGES_HEALTH_H
