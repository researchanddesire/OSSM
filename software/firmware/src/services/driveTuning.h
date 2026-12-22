#pragma once

#include <cstdint>

#include "drive_tuning_logic.h"

// Drive tuning: the 57AIM30's loop gains, acceleration ramp and output cap,
// written to the drive's RAM only (never saved: register 0x14 is never
// written) and put back to the drive's own values afterwards. The registers,
// their ranges and the rules for their low digits are in
// lib/OSSMLogic/src/drive_tuning_logic.h.
//
// The drive's own values go back:
//   - when a tuning session ends (endSession),
//   - on every Stop, fault and exit (restore(), from the state machine's
//     menu, error and emergency-stop actions),
//   - before every homing run (restoreAndWait from the homing task), and
//   - after a restart of the processor, which the servo stays powered
//     through and keeps its RAM: the originals are kept in NVS while the
//     drive holds anything else (begin()).
//
// Only where this board is the RS-485 bus's one master and the drive runs on
// STEP/DIR (the same place the Force Limit writes 0x18). Elsewhere nothing is
// written and available() is false.
namespace driveTuning {

// At boot, after initOssmHat(). Reads the NVS record of a session that a
// restart cut short and asks for those values back. Never blocks on the bus.
void begin();

// The drive can be tuned now: an OSSM HAT on a bus this board owns, the
// drive on STEP/DIR, and a full read of its registers in the last 3 s.
bool available();

// Who holds a session. One at a time: the Drive Tuning Lab (bench tests),
// the Stiffness setting during play, or teach by hand while it records.
enum class Owner : uint8_t { None, Lab, Stiffness, Teach };

// Bit i stands for drive_tuning::registers[i]. allRegisters is the five
// tuning registers (0x03, 0x05, 0x06, 0x07, 0x18), not 0x01: only teach by
// hand asks for the output enable, with outputEnableBit.
constexpr uint8_t allRegisters = (1u << drive_tuning::tuningRegisterCount) - 1;
constexpr uint8_t outputEnableBit = 1u << (drive_tuning::registerCount - 1);
static_assert(drive_tuning::registers[drive_tuning::registerCount - 1] == drive_tuning::outputEnableRegister,
              "0x01 is the last register");

// Start a session (from a task, never a state-machine action): takes a fresh
// full read and records the drive's own values (RAM and NVS) of the registers
// in `registerMask` only; only those can be set and only those are put back.
// With 0x18 in the mask the Force Limit's cap is put back first, so 0x18 is
// recorded at the drive's own value. A session without 0x18 leaves the
// Force Limit's cap alone: putting 0x18 "back" on a Stop would raise the cap
// while the carriage may be held against something. Blocks at most
// `timeoutMs`. False when another owner's session is open, or the drive's
// values could not be read or are not ones to tune from.
bool beginSession(uint32_t timeoutMs, Owner owner = Owner::Lab,
                  uint8_t registerMask = allRegisters);
bool sessionActive();
Owner sessionOwner();

enum class Result : uint8_t {
    Applied,     // answered and read back
    Rejected,    // answered, but a full read showed the drive kept another value
    NoAnswer,    // not answered or not read back in time
    NotPossible, // no session, bus not owned, or the register is never written
};
const char *resultName(Result result);

// Write `value` (shaped by drive_tuning::shape: clamped, 0x05/0x07 keep the
// drive's parity, 0x18 units digit 0) and wait for it to be read back, at
// most `timeoutMs`. `applied` receives the value sent. From a task.
Result set(uint16_t reg, int32_t value, uint16_t *applied = nullptr,
           uint32_t timeoutMs = 1500);

// Ask for `value` (shaped as set()) without waiting: for live editing while
// the carriage moves. The newest request replaces an unsent one. False when
// it cannot be written (no session, not tunable, bus not owned). `applied`
// receives the value asked for; current() shows when the drive has it.
bool request(uint16_t reg, int32_t value, uint16_t *applied = nullptr);

// The drive's own value of `reg` as recorded at beginSession; 0 when none.
uint16_t original(uint16_t reg);
// What the drive holds now (last full read or confirmed write); 0 unknown.
uint16_t current(uint16_t reg);
// The following error from the last full read (registers 0x0C/0x0D), in
// encoder counts, with the read's time. False without a recent full read.
bool followingErrorCounts(int32_t &counts, uint32_t &atMs);

// Ask for the drive's own values back. Never blocks; safe from a
// state-machine action. Does nothing when nothing was changed.
void restore();
// restore(), then wait until the drive reads back its own values (at most
// `timeoutMs`), and forget the NVS record unless a session is still open.
// True when nothing is left to put back. From a task: the homing task calls
// it before it enables the motor.
bool restoreAndWait(uint32_t timeoutMs);
// restoreAndWait, and the session is over. Does nothing (false) while
// another owner's session is open.
bool endSession(uint32_t timeoutMs, Owner owner = Owner::Lab);

}  // namespace driveTuning
