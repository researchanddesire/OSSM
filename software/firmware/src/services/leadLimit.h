#pragma once

#include <cstdint>

#include "lead_limit_logic.h"

// Warm Up Mode's lead limit (docs/warm-up-lead-limit.md, pure logic in
// lib/OSSMLogic/src/lead_limit_logic.h). While Warm Up Mode runs on STEP/DIR
// with an OSSM HAT, the pulses may lead the carriage's measured position by
// at most a few millimetres more than a free carriage trails anyway: as the
// carriage falls behind (a body slows it), the running move's pulse speed is
// eased down, and as it catches up (the body moves away) eased back up to
// what the pattern asked for. So there is never a stored move for the
// carriage to lunge through. settings.speed is never touched; the drive
// guard's speed ceiling still applies on top.
namespace leadLimit {

// Whether tick() has anything to do in this pass. Outside Warm Up Mode it has
// not, once it has taken its limit back: the Force Limit asks every 5 ms, and
// only to read the calculation from flash that often keeps the core busy.
bool due();

// One pass, from the Force Limit's 5 ms reading on the esp_timer task
// (forceLimit.cpp watch()). `lagMm` is commanded minus measured at the last
// carriage reading `sequence`, along the extension axis; `measuredMm` that
// reading's position on the same axis and `measuredAtMs` when it was taken;
// `strokeFrame` true while the step
// counter is in the Stroke Engine frame. Never blocks.
void tick(uint32_t nowMs, bool sampleValid, uint32_t sequence, float lagMm, float measuredMm, uint32_t measuredAtMs,
          float lagScale, bool strokeFrame);

// Development builds (`lead sim ...`): a simulated obstacle. Non-zero is the
// output cap register the Force Limit's writer must request this pass
// instead of its own. 0 in other builds and while no simulation runs.
#if defined(VERSIONDEV)
uint16_t simulatedCap(uint32_t nowMs, bool sampleValid, float measuredMm);
#else
inline uint16_t simulatedCap(uint32_t, bool, float) { return 0; }
#endif

struct Status {
    bool enabled = true;     // `lead on|off`
    bool active = false;     // Warm Up Mode on STEP/DIR, a move running (on or off)
    bool governing = false;
    float leadMm = 0;
    float allowedMm = 0;
    float limitMmS = 0;      // 0 = none
    float commandedMmS = 0;
    float wantedMmS = 0;
    float carriageMmS = 0;   // measured, along the extension axis
    float freeLeadMm = 0;    // the free lead learned this session
    float measuredMm = 0;
    uint32_t sequence = 0;
    uint32_t engagements = 0;
    float peakLeadMm = 0;
    lead_limit::Tuning tuning;
    uint16_t simCap = 0;     // the simulation's cap register, 0 = off
};
Status status();

// USB serial: `lead` prints RAD_LEAD {...}; `lead stream <hz>` prints a
// LEAD,... line per carriage reading in Warm Up Mode (at most 50 a second, 0
// stops), and an image without the limit measures only for that; `lead
// reset` clears the peak and count. Development builds also take `lead
// on|off`, `lead mm|gain|engage|trail|creep|free|learn|grace <value>`, `lead defaults` and `lead sim
// <capPercent> <fromMm> [holdMs]` / `lead sim off`, and for scripted runs
// `lead play <speed%>` (Warm Up Mode from the menu, speed as a Bluetooth
// controller sets it), `lead speed <speed%>` and `lead stop` (back to the
// menu, knob restored). True when it was one.
bool consoleCommand(const char *command);
void consolePoll();
// True while a stream of it is on: only then consolePoll() has anything to do.
bool consoleBusy();

}  // namespace leadLimit
