#ifndef OSSM_TEACH_H
#define OSSM_TEACH_H

#include <cmath>
#include <cstdint>

#include "teach_logic.h"

// Teach by hand: record a stroke by moving the rod, save it as a drawn
// pattern and play it back (menu, under Pressure Hold, with an OSSM HAT that
// owns the bus in STEP/DIR): docs/teach-by-hand.md, rules in
// lib/OSSMLogic/src/teach_logic.h.
//
// Wired remote: turn the encoder (or double press) to pick Free (output off) or Guided (soft
// gains, least cap); press to record, press again to stop. On the review
// page a press saves the recording to a pattern slot and opens Streaming
// (complete its preflight, then double press to play), a double press
// records again. A long press or go:menu stops what is running, puts the
// drive's own values back and leaves; a second long press while it does
// stops at once. Every way out leaves the servo's cap at its least
// (emergencyStop -> pressure_hold::slack) and puts the drive's own 0x01 and
// gains back (driveTuning::restore).
namespace teach {

// State-machine actions; none of them block. start() runs the mode's task
// (from the mode's entry). press() is the button (record, stop, save),
// again() the double press (record again), leave() a long press or a menu
// request: the task stops, restores, and posts TeachLeft.
void start();
void press();
void again();
void leave(bool unhome);
bool leaving();

struct Status {
    bool running = false;
    Phase phase = Phase::Ready;
    Method method = Method::Free;
    // Free: the motor is disabled on its enable line (ENA HIGH) while recording.
    bool enableOff = false;
    // Free was asked for and the drive switched its output off (0x01 = 0).
    bool outputOff = false;
    // Free was asked for and the drive kept 0x01 (recorded Guided instead).
    bool outputOffRefused = false;
    bool gainsSoft = false;
    uint16_t capKnown = 0;
    bool capInForce = false;
    StopCause stopCause = StopCause::None;
    Outcome outcome = Outcome::Ok;
    uint32_t recordedMs = 0;
    uint32_t samples = 0;       // ticks logged
    uint32_t outOfRange = 0;    // ticks with the rod past an end of the stroke
    float measuredMm = NAN;
    float commandedMm = NAN;
    float lagMm = 0;
    float shallowestSeenMm = NAN;
    float deepestSeenMm = NAN;
    uint32_t follows = 0;       // target moves
    bool needsRehome = false;
    int32_t followingErrorCounts = 0;  // at the end of recording (full read)
    bool followingErrorKnown = false;
    // The pattern (review).
    uint32_t periodMs = 0;
    float loMm = 0;
    float hiMm = 0;
    float depthPercent = 0;
    float strokePercent = 0;
    float rmsErrorMm = 0;
    float maxErrorMm = 0;
    float peakMmS = 0;
    float realTimeSpeedPercent = 0;
    int savedSlot = -1;
    bool saveFailed = false;
};
Status status();

// The taught travel window, for Streaming's start (ossmResetSettingsStreaming):
// when the selected slot is the one teach by hand saved last, the Depth and
// Stroke that put its travel back where it was recorded. Once only.
bool takeTaughtWindow(int selectedSlot, float &depthPercent, float &strokePercent);

// USB serial (services/serialIdentity.cpp): `teach` prints RAD_TEACH {...};
// `teach stream <hz>` prints a TEACH,... line at most that often (0 stops);
// `teach pattern` prints the last pattern's samples. Development builds also
// take `teach enter`, `teach method free|guided`, `teach record`, `teach
// stop`, `teach save`, `teach again`, `teach leave`, `teach play`, `teach
// synth <lo> <hi> <hz> <seconds>` and `teach set <name> <value>`
// (docs/teach-by-hand.md). True when the command was one of these.
bool consoleCommand(const char *command);
void consolePoll();

}  // namespace teach

#endif  // OSSM_TEACH_H
