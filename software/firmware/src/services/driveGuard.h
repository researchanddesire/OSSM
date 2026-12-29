#pragma once

#include <cstdint>

#include "drive_guard_logic.h"

// Thermal and supply guard, and the servo's alarm messages, for machines
// with an OSSM HAT (lib/OSSMLogic/src/drive_guard_logic.h for the rules,
// docs/drive-guard.md for the procedure and thresholds).
//
// It reads what every telemetry read already carries (0x0E alarm, 0x11
// supply, 0x12 temperature, 0x13 output, 0x10 speed) on a 20 ms esp_timer
// callback: no task, no bus traffic, nothing written to the drive. What it
// does with them:
//
//   Moves. While a play mode runs, every move's top speed is held under a
//   ceiling (heat's share of the machine's top speed, and what the settled
//   supply reaches), and every acceleration is scaled down when turn-round
//   pumps near the over-voltage alarm, from the next move on: one that is
//   under way keeps its brake (services/motorMotion.cpp). The speed the user
//   set (settings.speed, the knob, BLE) is not changed. When the servo goes
//   silent, the limits stay as they are until play ends.
//
//   The output cap. Past the derating temperature the Force Limit's setting
//   in force comes down (forceLimit::setGuardPercent); the cap follows by
//   the Force Limit's own rules.
//
//   Stops. At the stop temperature, or on a halting alarm, the play screen
//   ends play (takeStop): a cool-down page, or the error page with the
//   alarm's message and recovery step.
//
// Works on every bus mode, the ALT board included: it only reads.
namespace driveGuard {

// At boot, after motor::begin().
void begin();

// The play screen's task, while a play mode runs (Simple Penetration,
// Stroke Engine, Streaming). Only then are moves limited.
void setPlaying(bool playing);

// The limits a move gets now (services/motorMotion.cpp): speed ceiling in
// steps per second (0 = none) and the acceleration's share (1 = none). Not
// playing, or no HAT when play began: none. Never blocks; safe anywhere.
uint32_t speedCeilingHz();
float accelShare();
// The Force Limit is braking a stroke against a body (forceLimit::endStroke
// sets it around its brake): the lead limit leaves the pulses alone.
void setBraking(bool braking);
bool braking();
// Changes whenever either of the above changes, so a move can tell whether
// its speed must be put again.
uint32_t limitsGeneration();
// A move or a drawing of the running play goes slower than it was asked to,
// because of the ceiling. The header says "slowed" while these come in.
void noteSlowed();

enum class Stop : uint8_t { None, CoolDown, Alarm };
// Once per cause: play has to end now. For Alarm, alarmText() is the error
// page's text. Call from the play screen's task.
Stop takeStop();
// A stop takeStop() returned that could not be acted on yet.
void putBackStop(Stop stop);
// Text for the error page of the last halting alarm.
const char *alarmText();

// The cool-down page lets go when this turns false.
bool hot();

struct Status {
    bool available = false;  // a HAT is answering
    bool playing = false;
    // Readings.
    float temperatureC = 0;  // smoothed
    float peakC = 0;         // highest this boot
    float settledVolts = 0;
    float peakVolts = 0;     // turn-round peaks, decaying
    float maxPeakVolts = 0;  // highest this boot
    uint16_t alarm = 0;
    uint32_t alarms = 0;     // halting alarms seen this boot
    // The thresholds in use (drive_guard::ThermalConfig).
    float derateFromC = 0;
    float stopC = 0;
    float resumeC = 0;
    // What the guard does.
    drive_guard::Thermal thermal = drive_guard::Thermal::Unknown;
    drive_guard::Notice notice = drive_guard::Notice::Ok;
    float thermalSpeedShare = 1;
    int capPercent = 100;        // Force Limit setting the heat allows
    float supplyTopMmS = 0;      // what the supply reaches
    float ceilingMmS = 0;        // the move ceiling in use (rate-limited)
    float maxMmS = 0;            // the machine's top speed
    float accelShare = 1;
    bool lowSupply = false;
    // Measured on this machine (report only): the reach per volt at full
    // output, with the speed and supply it was seen at.
    float fitReachMmSPerVolt = 0;
    float fitSpeedMmS = 0;
    float fitVolts = 0;
    uint32_t fitSamples = 0;
    // Development builds: readings replaced for a scripted test.
    bool simulated = false;
};
Status status();

// The play screen's header while the guard has something to say; empty
// otherwise. At most 21 characters. The play screen lets it take turns with
// the mode's own header (drive_guard::guardHasHeader).
void headerText(char *out, unsigned size);

// USB serial (services/serialIdentity.cpp): `guard` prints RAD_DRIVE_GUARD
// {...}; `guard stream <hz>` a DRIVE_GUARD,... line at most that often (0
// stops); `guard reset` forgets peaks and the reach fit. Development builds
// also take `guard sim temp|volts|alarm <value>`, `guard sim off` and
// `guard set <name> <value>` (docs/drive-guard.md). True when the command
// was one of these.
bool consoleCommand(const char *command);
// From the console task, every pass while the stream is on: its lines.
void consolePoll();
// True while a stream of it is on: only then consolePoll() has anything to do.
bool consoleBusy();

}  // namespace driveGuard
