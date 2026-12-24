#ifndef OSSM_BELT_TENSION_BELT_TENSION_H
#define OSSM_BELT_TENSION_BELT_TENSION_H

// Belt tension test, run from the wired remote's menu ("Belt Tension") on a
// machine with an OSSM HAT whose drive is on STEP/DIR and whose bus this
// board owns (the case where the Force Limit lowers the servo's own output
// cap, register 0x18, RAM only).
//
// The carriage is pressed against the rear hard stop at rising output caps
// until the belt skips a tooth (lib/OSSMLogic/src/belt_tension_logic.h). The
// result is the highest cap the belt held, as a share of the servo's own cap.
// The user is then asked to tighten the tension screw, enters on the knob how
// far they turned it, and presses to try again; the next run picks up at the
// cap that slipped. Every level and every attempt is printed on the USB
// console as a `BELT_TENSION` line, so the screw-turn to tension relationship
// can be learned from the logs. Procedure: docs/belt-tension-test.md.
//
// Tension Test Simple ("Tension Test Simple" in the menu, any board): full
// torque, no drive writes. Steps the command past the rear stop in 0.1 mm
// increments and logs the board's analog current at each step as a
// `BELT_SCAN step` line; a HAT's position and current are logged beside it
// for validation only.
namespace belt_tension_test {

// Picks the test the next start() runs (menu action): false = force levels,
// true = Tension Test Simple.
void select(bool simpleTest);

// State machine action on entering "beltTension": claims the screen and
// starts the test's task.
void start();

// A short press of the wired remote's button while the test runs.
void press();

// Entering a test homes first when the machine is not homed. These mark
// that, so homing goes straight on into the selected test instead of the
// menu (Alex, 2026-12-14). The menu clears the mark.
void setResumeAfterHoming(bool resume);
bool resumeAfterHoming();

// True from a slip in a test session until a homing is done or the next test
// starts, and from the start of a push until the test has judged that the belt
// held. A slip moves the carriage against the motor, so leaving such a session
// drops the home and shows a page whose click homes again; leaving one without
// a slip keeps the home (Alex, 2026-12-14).
bool beltSlippedThisSession();
void pretendSlip();  // bench only
void forgetSlip();  // a homing is done

// The homing that this click starts shows "belt slipped, re-homing" instead
// of the usual homing page. takeRehomeNotice() reads and clears the mark.
void noteRehomeAfterSlip();
bool takeRehomeNotice();

}  // namespace belt_tension_test

#endif  // OSSM_BELT_TENSION_BELT_TENSION_H
