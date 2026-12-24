#pragma once

#include <cstdint>

#include "stiffness_logic.h"

// Stiffness (0-100): how much the rod gives when it meets a body, separate
// from the Force Limit. 100 is the drive's own loop gains (stock, firm); lower
// settings soften the 57AIM30's position gain, speed gain and speed integral
// (lib/OSSMLogic/src/stiffness_logic.h). The registers are written to the
// drive's RAM only, through the drive tuning layer (services/driveTuning.h),
// and only where this board is the RS-485 bus's one master and the drive
// runs on STEP/DIR. Elsewhere the setting is kept but does nothing.
//
// When: only while a play mode runs. A change is written once the carriage
// has stood still for a moment (stiffness::RestDetector): at the start of
// play, with the speed at 0, or at a pause in a pattern. Live writes while
// moving wait for the bench (stiffness::liveWritesKnownSafe).
//
// The drive's own values go back on every way out of play: the menu, a Stop
// (long press, emergency stop), the error page, before every homing run and
// after a processor restart. Those calls are the drive tuning layer's own;
// this service also ends its session when play ends.
//
// A short-lived task does the writes (each one blocks until it is read back)
// and exists only while play runs at a setting under 100, or while the drive
// still holds a setting of ours: at 100 no task, no bus traffic and no RAM
// are used.
namespace stiffness {

// At boot, after driveTuning::begin(). Loads the stored setting.
void begin();

// The setting, 0-100.
int percent();
// Set it (the wired remote's page, Bluetooth, the serial console).
// `storeNow` writes it to NVS at once when no play mode runs (a flash
// write); during play the service's task stores it once it is applied, and
// the menu stores it when it opens. The page passes false: it changes the
// value on every click of the knob, and the menu it returns to stores it.
void setPercent(int value, bool storeNow = true);
// Write the setting to NVS if it changed. Blocks for a flash write.
void store();

// State-machine actions: a play mode starts, or play is over (menu, Stop,
// error; this also ends a preview). Never block.
// `atTurnRounds` false: a running change waits for rest (modes that
// measure or hold, where a gain change mid-move would skew the result).
void play(bool atTurnRounds = true);
void rest();
// The Stiffness page holds the carriage still with the motor on, so the
// setting can be felt by hand: while on, the setting is applied as it is
// turned, exactly as during play at rest, and the drive's own values go
// back when the page closes (rest()). Never blocks.
void preview(bool on);

// The drive can take a stiffness setting here (same as drive tuning).
bool available();

struct Status {
    bool available = false;
    int percent = defaultPercent;
    bool playing = false;
    bool previewing = false;   // the Stiffness page holds the carriage
    bool session = false;      // the drive's own gains are on record
    bool pending = false;      // a change waits to be written
    bool waitingForRest = false;  // ...for the carriage to stand still
    bool failed = false;       // the last change was not taken; see note
    Gains own;                 // the drive's own values (0 = not read)
    Gains applied;             // what the drive holds now, as written
    Gains target;              // what the setting asks for
    float lagScale = 1;
    uint32_t changes = 0;      // changes completed this boot
    uint32_t failures = 0;
};
Status status();

}  // namespace stiffness
