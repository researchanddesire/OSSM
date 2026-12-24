#ifndef OSSM_FIND_DEPTH_H
#define OSSM_FIND_DEPTH_H

#include <cstdint>

#include "auto_depth_logic.h"

// Auto-depth by touch: Menu > Find Depth (under Teach by Hand, with an OSSM
// HAT that owns the bus in STEP/DIR). docs/auto-depth.md; rules in
// lib/OSSMLogic/src/auto_depth_logic.h.
//
// Controls: a press touches (a slow approach at Warm Up Mode's cap, stop on
// contact, retract at once); the encoder sets the margin (Depth = contact
// less margin); a double press forgets the found depth; a long press or
// go:menu retracts if the carriage is out and leaves (a second long press
// stops at once). The next Stroke Engine or Streaming session starts at the
// found Depth (takeDepthPercent). Every way out drops the servo's cap to the
// least it has (emergencyStop does too, through forceLimit's pressure cap).
namespace find_depth {

// State-machine actions; none block.
void start();
void press();
void forget();
void leave();
bool leaving();

// For a play mode's settings reset: the Depth (0-100) that puts the mode's
// deepest point at the found depth on this rail. False when none is found,
// or the machine was homed to a different rail since.
bool takeDepthPercent(auto_depth::Target target, float railMm, float &depthPercent);

struct Status {
    bool running = false;
    auto_depth::Phase phase = auto_depth::Phase::Ready;
    auto_depth::Abort lastAbort = auto_depth::Abort::None;
    pressure_hold::ContactCause contactCause = pressure_hold::ContactCause::None;
    float capPercent = NAN;
    float railMm = 0;
    float marginMm = 10;
    // The last touch.
    float targetAtStopMm = NAN;   // STEP target once stopped
    float lagMm = NAN;            // from the settled following error
    bool lagFresh = false;
    float measuredMm = NAN;       // 0x16/0x17 at the same moment
    float contactMm = NAN;        // what was taken
    bool disagree = false;        // the two differ by more than disagreeMm
    float contactForcePercent = NAN;
    float contactLagMm = NAN;     // the Force Limit's lag when contact fired
    uint32_t approachMs = 0;
    // What is kept.
    auto_depth::Found found;
    float depthMm = NAN;          // found contact less margin
    float strokeEnginePercent = NAN;
    float streamingPercent = NAN;
    // Live.
    float commandedMm = NAN;
    float liveMeasuredMm = NAN;
    float liveLagMm = 0;
    int forcePercent = 0;
    bool held = false;
    uint32_t touches = 0;
    uint32_t contacts = 0;
    // `finddepth repeat`.
    uint8_t repeatLeft = 0;
    auto_depth::Spread spread;
};
Status status();

// USB serial (services/serialIdentity.cpp): `finddepth` prints
// RAD_FINDDEPTH {...}; `finddepth stream <hz>` prints FINDDEPTH,... lines.
// Development builds also take `finddepth enter|go|clear|leave`,
// `finddepth margin <mm>`, `finddepth repeat <n>` and
// `finddepth set <name> <value>` (docs/auto-depth.md).
bool consoleCommand(const char *command);
void consolePoll();
// True while a stream of it is on: only then consolePoll() has anything to do.
bool consoleBusy();

}  // namespace find_depth

#endif  // OSSM_FIND_DEPTH_H
