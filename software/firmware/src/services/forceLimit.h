#pragma once

#include <cstdint>

#include "force_estimate_logic.h"
#include "held_stroke_logic.h"

// Force Limit ("Warm Up Mode") for machines with an OSSM HAT. The setting is
// settings.force (0-100 %, 100 = off). It is enforced in one of two ways:
//
//   In the motor. When this board is the RS-485 bus's one master and the
//   servo runs on STEP/DIR, the setting becomes the servo's own output cap
//   (lib/OSSMLogic/src/drive_cap_logic.h). A carriage that meets something
//   stops there and presses no harder than the setting; the mode that owns
//   the motor stops feeding steps and the carriage presses there, following
//   if what holds it gives way, for as long as the stroke would still have
//   travelled out. It turns round when the stroke would have, and Stroke
//   Engine brings it back slower, so that it ends where and when the
//   pattern's own retraction would have (lib/OSSMLogic/src/held_stroke_logic.h).
//
//   From the current reading. Everywhere else (the ALT board, a shared
//   bus), a few readings over the ceiling end the extending stroke early
//   (lib/OSSMLogic/src/force_limit_logic.h).
//
// Neither changes the speed the user set.
namespace forceLimit {

// Call once at boot, after motor::begin(). Allocates the reading timer; it
// does not run until a HAT answers.
void begin();

// An OSSM HAT answered, so the motor's load can be read. Without one the
// setting does nothing and Warm Up Mode is not offered. The first true
// answer starts the readings (a timer callback, no task of its own): every
// 5 ms, and every 50 ms while no limit is set and nothing moves.
bool available();

// A HAT answered and the setting is not off: reaching the ceiling ends
// extending strokes.
bool active();

// Multiply the requested speed by this: 1, or 0 while a ceiling is set and
// the HAT's readings are missing. Reaching the ceiling never changes it; the
// speed the user set is kept.
float speedScale();

// True once when the mode that owns the motor has to stop its extending
// stroke where it is (see endStroke): the carriage is held short of the
// commanded position (in the motor) or the ceiling was passed (from the
// current reading). yieldWaits() then says what follows. A streamed position
// waits where it stopped until the stream retracts.
bool takeYield();

// After takeYield() returned true: true when the carriage is pressing at the
// motor's own cap, so the mode waits out the rest of the stroke's time before
// its retraction; false when the stroke ends early and the retraction
// follows at once.
bool yieldWaits();

// Where the carriage is, for a mode that holds a stroke at the motor's cap:
// the servo's own reading in the step counter's frame, and whether it is
// held short of the commanded position. Known only while the limit is
// enforced in the motor and the readings are fresh.
held_stroke::Carriage heldCarriage();

// No play mode owns the motor any more (the menu, an error page): the servo
// gets its own cap back as soon as the carriage is not held against
// something. Never blocks.
void rest();

// Homing needs the servo's whole output to find the end stops. Puts the
// servo's own cap back if this firmware lowered it (in this boot, or before a
// restart the motor stayed powered through) and waits for the servo to
// confirm, at most `timeoutMs`. Call from the homing task before it enables
// the motor. False when the cap could not be confirmed.
bool releaseDriveCap(uint32_t timeoutMs);

// The highest reading since the last call, on the setting's 0-100 scale, for
// the play screen's chart. 0 without a HAT.
int takePeakPercent();

// Brake the move that is running within 40 ms (a millimetre or two at
// warm-up speeds). Blocks until stopped, at most 400 ms. Call from the task
// that commands the motor.
void endStroke(uint64_t owner, bool (*validator)(uint64_t));

// A new play session: forget earlier yields and the eased speed.
void restart();

// Belt tension test (src/ossm/belt_tension): hold the servo's cap at exact
// values instead of the Force Limit's choice. beginFixedCap() records the
// servo's own cap for a restart, as a play mode does, and is false where
// the cap cannot be written (no OSSM HAT, another master on the bus, a drive
// in serial control, or its own cap not read yet). setFixedCap() asks for a
// register value (tenths of a percent, units digit 0); the caller raises it
// only while the carriage is free. endFixedCap() hands the cap back: the
// servo's own value returns once the carriage is not held (as after play).
// Never blocks.
bool beginFixedCap();
void setFixedCap(uint16_t registerValue);
void endFixedCap();
// The servo's own cap (register value), 0 until read.
uint16_t ownCapRegister();
// The cap the servo holds now, as last read or confirmed (0 = not read).
uint16_t knownCapRegister();

// For a remote's force gauge: the highest recent reading on the Force
// Limit's own 0-100 scale (lib/OSSMLogic/src/force_gauge_logic.h), so it
// meets the setting where the machine backs off. Reading it changes
// nothing. 0 without a HAT.
int loadPercent();

// The Stiffness setting lowered the servo's position gain: a free carriage
// trails its command by `scale` times the stock lag, and the hold detection's
// allowance for speed grows to match (drive_cap::Controller::setLagScale).
// 1 = the drive's own gains. Never blocks.
void setLagScale(float scale);

// The thermal guard (services/driveGuard.h) lowers the setting in force to
// at most `percent` (100 = no limit from the guard) while the motor is hot:
// the cap then comes down by the Force Limit's own rules (in the motor: never
// raised while held, RAM only). settings.force, what the user set, is not
// changed. Never blocks.
void setGuardPercent(int percent);
int guardPercent();

// The Stiffness setting's gains in the drive now, as shares of the drive's
// own: position gain 0x07 and speed gain 0x05 (1 = own). The force reading
// scales the following error's push by them. Never blocks.
void setLoopGainShares(float position, float speed);

// The force reading (lib/OSSMLogic/src/force_estimate_logic.h). Every
// reading above (the gauge, the play screen's trace, the ceiling of the
// retract-early method) is the push the blend estimates, on the supply-current
// scale those were measured on. Source::Supply goes back to the supply
// current above free travel, for comparison on the bench.
force_estimate::Source source();
void setSource(force_estimate::Source source);
// The estimate's constants (not measured yet; RAM only, back to the
// defaults at restart). Development builds set them over USB serial.
force_estimate::Constants constants();
void setConstants(const force_estimate::Constants &constants);

// The constant-pressure hold (src/ossm/pressure_hold, docs/pressure-hold.md)
// sets the servo's output cap itself: `referencePercent` is a cap at the
// reference supply (drive_cap::Model), scaled by the settled supply, never
// above the servo's own and with units digit 0. NAN or 0 hands the cap back
// to the Force Limit, which raises it only once the carriage is not held
// (rest(), or the next play mode). Only after restart() armed the cap, on a
// bus this board owns in STEP/DIR; homing's release still wins. Never blocks.
void setPressureCapPercent(float referencePercent);
// The same for a mode that ends. Without effect once another play mode has
// started (restart()): the cap is that mode's then, and put to the least it
// would play without any force.
void endPressureCap(float referencePercent);
// The register value the hold asks for now; 0 for none.
uint16_t pressureCapRegister();
// The drive confirmed the hold's cap: it holds what the hold asks for.
// Nothing presses until this is true.
bool pressureCapInForce();
// Record the servo's own cap (NVS) and allow lowering it, as a play mode's
// restart() does; false until the servo's cap has been read on a bus this
// board may write. From a task (one flash write per machine).
bool armPressureCap();
// Write the hold's cap once more, before the servo's 3 s stall halving
// (requestOssmHatOutputCapRewrite). Never blocks.
void rewritePressureCap();

struct ForceReading {
    bool available = false;
    force_estimate::Source source = force_estimate::Source::Blend;
    uint32_t sequence = 0;     // telemetry reading it came from
    uint32_t atMs = 0;
    // What the drive reported.
    float dutyPercent = 0;        // as the drive reported it
    float dutyOffsetPercent = 0;  // what it reports at rest, taken off (DutyOffset)
    bool dutyOffsetLearned = false;
    float volts = 0;
    float speedRpm = 0;
    float supplyAmps = 0;
    float accelMmS2 = 0;
    bool followingErrorKnown = false;
    int32_t followingErrorCounts = 0;
    uint32_t followingErrorAgeMs = UINT32_MAX;
    bool followingErrorWanted = false;  // the reads are widened for it
    bool catchingUp = false;            // the error is lag being made up: not counted
    float positionShare = 1;
    float speedShare = 1;
    force_estimate::Estimate estimate;
    float supplyLoadAmps = 0;  // the supply current above free travel
    float loadAmps = 0;        // what the readings use, by source
    int percent = 0;           // loadAmps on the Force Limit's 0-100 scale
    // Calibration from this reading alone; NAN when it does not qualify.
    float fitOhms = NAN;
    float fitKe = NAN;
};
ForceReading forceReading();

// USB serial (services/serialIdentity.cpp): `force` prints RAD_FORCE {...};
// `force stream <hz>` prints a FORCE,... line per new reading, at most that
// often (0 stops); development builds also take `force blend|supply` and
// `force <constant> <value>` (docs/force-reading.md). True when the command
// was one of these.
bool consoleCommand(const char *command);
// From the console task, every pass while the stream is on: its lines.
void consolePoll();
// True while a stream of it is on: only then consolePoll() has anything to do.
bool consoleBusy();

struct Status {
    bool available = false;
    int percent = 100;
    float ceilingAmps = 0;   // 0 when off
    float amps = 0;          // last reading
    float speedScale = 1;    // 0 while the readings are missing, else 1
    uint32_t yields = 0;     // strokes ended early at the ceiling
    bool stale = false;
    // Enforced by the servo's own output cap (see the top of this file).
    bool inMotor = false;
    float capPercent = 0;    // the servo's cap now, 0 when not read
    float ownCapPercent = 0; // the servo's own value
    float floorPercent = 0;  // the cap a setting of 0 % asks for now, 0 when not in control
    bool pressing = false;   // held short of the commanded position
    float lagMm = 0;         // commanded minus measured, at the last reading
    uint32_t holds = 0;      // strokes that waited at the cap
    uint32_t capWrites = 0;
    uint32_t capFailures = 0;
    int guardPercent = 100;  // the thermal guard's ceiling on the setting
    // The force reading (see ForceReading).
    force_estimate::Source source = force_estimate::Source::Blend;
    float pushNewtons = 0;
};
Status status();

}  // namespace forceLimit
