#ifndef OSSM_PRESSURE_HOLD_H
#define OSSM_PRESSURE_HOLD_H

#include <cstdint>

#include "pressure_hold_logic.h"

// Constant-pressure hold and grind (menu, under Warm Up Mode, with an OSSM
// HAT that owns the bus in STEP/DIR): docs/pressure-hold.md, rules in
// lib/OSSMLogic/src/pressure_hold_logic.h.
//
// Controls: the speed knob (or the Bluetooth speed) is the pressure; at zero
// the carriage retracts and waits. The encoder sets the control the button
// selects: Past (how far past contact the target goes, settings.depth),
// Motion (steady, pulse or wave, settings.sensation) and Swing (how far a
// pulse or wave dips, settings.stroke); Bluetooth set:depth, set:sensation
// and set:stroke set the same. A double press releases (retracts) and a
// second one approaches again. A long press, go:menu and the drive guard
// retract first and then leave; an emergency stop leaves at once. Every way
// out drops the servo's cap to the least it has (no push) before anything
// else.
namespace pressure_hold {

// State-machine actions. start() runs the mode's task (from the mode's
// entry); press() and release() are the button and double press; leave()
// is a long press or a menu request: the task retracts and then posts
// PressureHoldLeft. slack() drops the cap to the least the servo has, at
// once (every way out, emergency stop included). None of them block.
void start();
void press();
void release();
void leave(bool unhome);
void slack();
// leave() was asked and the task has not finished it yet.
bool leaving();

struct Status {
    bool running = false;
    Phase phase = Phase::Waiting;
    Retract lastRetract = Retract::None;
    ContactCause contactCause = ContactCause::None;
    StallKeeper keeper = StallKeeper::Rewrite;
    float pressure = 0;       // the knob, 0-100
    float pastMm = 0;
    MotionChoice motion;
    float swing = 0;
    float capPercent = NAN;   // asked for, at the reference supply
    uint16_t capRegister = 0; // the register value it came to
    uint16_t capKnown = 0;    // what the drive holds
    bool capInForce = false;
    float contactMm = NAN;
    float targetMm = NAN;
    float commandedMm = NAN;
    float measuredMm = NAN;
    float lagMm = 0;
    int forcePercent = 0;     // the force reading, Force Limit scale
    int earlyForcePercent = -1;  // 1 s into the hold
    bool halved = false;      // the held force fell to about half (see looksHalved)
    bool relief = false;
    uint32_t holdMs = 0;
    uint32_t rewrites = 0;
    uint32_t reliefs = 0;
    uint32_t approaches = 0;
    uint32_t contacts = 0;
};
Status status();

// USB serial (services/serialIdentity.cpp): `pressure` prints RAD_PRESSURE
// {...}; `pressure stream <hz>` prints a PRESSURE,... line at most that often
// (0 stops). Development builds also take `pressure enter`, `pressure knob
// <0-100|off>`, `pressure past|motion|swing <0-100>`, `pressure release`,
// `pressure leave`, `pressure keeper rewrite|relief|dither|none` and
// `pressure set <name> <value>` (docs/pressure-hold.md). True when the
// command was one of these.
bool consoleCommand(const char *command);
void consolePoll();
// True while a stream of it is on: only then consolePoll() has anything to do.
bool consoleBusy();

}  // namespace pressure_hold

#endif  // OSSM_PRESSURE_HOLD_H
