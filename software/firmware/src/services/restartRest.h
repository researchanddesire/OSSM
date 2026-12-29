#ifndef OSSM_SERVICES_RESTART_REST_H
#define OSSM_SERVICES_RESTART_REST_H

// After a restart that nobody asked for, the rod stays where it is until
// somebody presses the OSSM's own button (rules in restart_rest_logic.h,
// docs/after-a-restart.md).
//
// The chip names a crash, a watchdog and a dip in the supply. A power cut
// looks like switching on, so an open mode is noted in flash: once when the
// mode starts, before the rod moves, and once after it has ended and the rod
// rests. A start that rests is noted in the same place, before anything moves:
// a power cut right after a crash doesn't hide it. A flash write holds up both
// cores and must never fall into a stroke.
namespace restartRest {

// Once at start-up, before the state machine starts. `imageKnown` is false on
// the first start of a new image. True when the OSSM rests.
bool begin(bool imageKnown);

// The same without a decision, for newVersion::begin(), which comes first: a
// mode was open or the OSSM rested, and nobody has seen the page yet.
bool noted();

// A home is about to switch the motor on. Up to here a dip in the supply counts
// as part of switching the OSSM on.
void rodMayMove();

// The page stands in for the menu until a home is done.
bool waitsForPress();
void homed();

// A mode is about to start; the rod is still at rest.
void modeStarts();

// Every pass of the button task: forgets the mode once it is over, and either
// once the page has been up for ten seconds.
void tick();

}  // namespace restartRest

#endif  // OSSM_SERVICES_RESTART_REST_H
