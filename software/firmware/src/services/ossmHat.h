#pragma once

#include <cstdint>

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

// Which HAT driver this board has. The classic ESP32's (ossmHat.cpp) reads the
// servo over RS-485 and may change its settings; the S3 ALT board has its own,
// which only reads (ossmHatAlt.cpp). Neither moves the motor: that is STEP/DIR
// on every board. The name dates from when this driver could.
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(OSSM_ALT)
#define OSSM_HAT_SERIAL_BACKEND 1
#else
#define OSSM_HAT_SERIAL_BACKEND 0
#endif
#include "ossmHatPresence.h"
#include "drive_tuning_logic.h"
#include "step_dir_interlock.h"

// A single CRC-checked AIM read of 0x0E..0x17 (or a larger encompassing
// block). Encoder counts are 32768/revolution; STEP/DIR gear is unrelated.
struct OssmHatTelemetry {
    int32_t positionCounts = 0;
    float currentAmps = 0;
    float voltageVolts = 0;
    float speedRpm = 0;
    float temperatureC = 0;
    float outputPercent = 0;
    uint16_t alarm = 0;
    // Following error (registers 0x0C/0x0D, target minus carriage, encoder
    // counts), from the last read that covered them: the full read, or a
    // telemetry read widened by requestOssmHatFollowingError. Known stays true
    // once read; followingErrorAtMs says how old it is.
    bool followingErrorKnown = false;
    int32_t followingErrorCounts = 0;
    uint32_t followingErrorAtMs = 0;
    // The speed (0x10, rpm) read in the same frame as the following error.
    float followingErrorSpeedRpm = 0;
    uint32_t updatedAtMs = 0;
    uint32_t sequence = 0;
    // Changes after any telemetry gap longer than freshness. Position
    // references must bind to this epoch even if no getter observed the gap.
    uint32_t continuity = 0;
};

struct OssmHatStatus {
    // Detection is latched after a complete valid sample. A disconnected HAT
    // must never silently select the legacy sensors during a motion session.
    bool detected = false;
    bool fresh = false;
    bool passive = false;
    // The servo followed STEP/DIR (register 0 == 0) when that was last read.
    bool stepDirDrive = false;
    bool discoveryComplete = false;
    uint32_t baudRate = 0;
    uint32_t ageMs = UINT32_MAX;
    uint32_t validFrames = 0;
    uint32_t crcErrors = 0;
    // Measured accepted coherent samples over the last second. Readiness
    // requires at least a half-second observation, not an instantaneous rate.
    float sampleRateHz = 0;
    uint32_t sampleWindowMs = 0;
    uint16_t sampleCount = 0;
    bool startupReady = false;
};

struct OssmHatControlSnapshot {
    bool valid = false;
    uint16_t modbusEnable = UINT16_MAX;
    uint16_t outputEnable = UINT16_MAX;
    uint32_t updatedAtMs = 0;
    uint32_t continuity = 0;
};

// Verbatim FC03 response covering registers 0x00 through 0x19, including its CRC.
// The observation time uses the device uptime clock.
struct OssmHatDriveConfig {
    uint8_t frame[57] = {};
    uint32_t observedAtMs = 0;
    uint32_t continuity = 0;
    // One register, 0x00 to 0x19.
    uint16_t value(uint8_t reg) const {
        return static_cast<uint16_t>((frame[3 + 2 * reg] << 8) | frame[4 + 2 * reg]);
    }
};

#if OSSM_HAT_SERIAL_BACKEND
// Who polls the servo, and whether it follows STEP/DIR.
// Master: this board polls it and it is in RS-485 control, so nothing moves
//   until the motor's power is switched off and on.
// StepDir: this board polls it and it follows STEP/DIR.
// ReceiveOnly: another master (the Test Rig's PC guard) polls it.
enum class OssmHatBusMode : uint8_t { Undetected, Master, StepDir, ReceiveOnly };
OssmHatBusMode getOssmHatBusMode();
// The servo's registers 0x00 to 0x19 as last read. False when that was more
// than two seconds ago.
bool readOssmHatDriveConfig(OssmHatDriveConfig &out);
// Ask the UART owner to make its next read the full one (registers 0x00 to
// 0x19) instead of waiting for the once-a-second one. Does nothing on a bus
// another master owns: there the full reads are that master's. Never blocks.
void requestOssmHatDriveConfigRead();
// Widen every telemetry read to start at 0x0C, so the following error
// (0x0C/0x0D) arrives with each reading, while `wanted`. Costs four bytes a
// read: about 2 ms at 19200 baud, a tenth of the reading rate. The force
// reading asks for it only while the carriage is slow, where the following
// error counts (lib/OSSMLogic/src/force_estimate_logic.h). Does nothing on a
// bus another master owns. Never blocks; safe from a timer callback.
void requestOssmHatFollowingError(bool wanted);
// Device processing timestamps, independently sampled for fault diagnosis.
// They do not assert when a byte reached the UART pins.
struct OssmHatRxProgress {
    uint32_t pollAtMs, byteAtMs, publishAtMs, bytesSinceSample, crcSinceSample;
};
OssmHatRxProgress getOssmHatRxProgress();
#endif

#if OSSM_HAT_SERIAL_BACKEND
// Development builds only (src/services/registerScan.cpp): one read-only
// FC03 read of `count` (1-16) registers from `start`, sent by the UART owner
// in place of one telemetry read, under the same conditions as the output
// cap (this board the bus's one master, HAT detected, no serial position
// session, no stop on the bus). Registers below 0x1A are refused: the
// decoder treats a read of those as another master's request if its echo
// is heard. Never writes anything. Never blocks.
struct OssmHatRegisterRead {
    enum class Outcome : uint8_t { Pending, Words, Exception, NoReply, Refused };
    uint32_t serial = 0;  // which request this answers
    Outcome outcome = Outcome::Pending;
    uint16_t start = 0;
    uint16_t count = 0;
    uint16_t words[16] = {};
    uint8_t exception = 0;
    uint32_t atMs = 0;
};
// Returns the request's serial, 0 when refused at once.
uint32_t requestOssmHatRegisterRead(uint16_t start, uint16_t count);
OssmHatRegisterRead getOssmHatRegisterRead();
#endif

#if OSSM_HAT_SERIAL_BACKEND
// The servo's output cap (register 0x18, tenths of a percent), which the
// Force Limit lowers so the motor itself bounds its push
// (lib/OSSMLogic/src/drive_cap_logic.h). Written to the drive's RAM only,
// never saved, and only while this board is the bus's one master and the
// drive runs on STEP/DIR.
struct OssmHatOutputCap {
    // This board may write the register now and has read its value.
    bool possible = false;
    // Several writes in a row went unanswered; cleared by the next that is.
    bool unreliable = false;
    uint16_t known = 0;       // as last read or confirmed, 0 = not read yet
    uint16_t wanted = 0;      // the pending request, 0 = none
    uint32_t writes = 0;      // confirmed
    uint32_t failures = 0;    // unanswered or refused
    uint32_t confirmedAtMs = 0;
    uint32_t baudRate = 0;
};
OssmHatOutputCap getOssmHatOutputCap();
// Ask the UART owner to bring the register to `value` (0 = leave it alone).
// The newest request replaces the one before it. `urgent` sends a lower
// value at once instead of waiting for it to differ by a whole step. Never
// blocks; safe from a timer callback.
void requestOssmHatOutputCap(uint16_t value, bool urgent);
// Write the cap in force once more although the drive holds it. A 57AIM30
// that has pressed for 3 s halves its output (and rewrites 0x18 to half by
// itself); a write of the cap gives it back (constant-pressure hold,
// lib/OSSMLogic/src/pressure_hold_logic.h). Ends with the next confirmed
// write, or a request for another value. Never blocks.
void requestOssmHatOutputCapRewrite();

// Drive tuning (lib/OSSMLogic/src/drive_tuning_logic.h, used through
// src/services/driveTuning.h): single-register RAM writes of the registers in
// drive_tuning::registers only, sent by the UART owner between two telemetry
// reads under the same conditions as the output cap (this board the bus's
// one master, drive on STEP/DIR, no stop or serial procedure on the bus).
// Never saved: 0x14 is never written. A request for 0x18 takes the register
// from the Force Limit's cap until it is put back.
struct OssmHatTuningRegister {
    uint16_t reg = 0;
    bool requested = false;  // a value is wanted
    // The wanted value is the drive's own: the request ends by itself once a
    // full read shows it.
    bool restoring = false;
    uint16_t wanted = 0;
    // As last read in a full read, or confirmed by a write's echo.
    bool known = false;
    uint16_t value = 0;
    uint32_t readAtMs = 0;
    bool echoed = false;    // the last write was answered with the value
    bool verified = false;  // a full read after it showed the value
    // Answered, but the next full read showed another value (the drive did
    // not take it), or refused by the checks: not sent again until the next
    // request.
    bool rejected = false;
    uint32_t writes = 0;
    uint32_t failures = 0;
};
struct OssmHatTuning {
    bool possible = false;
    uint32_t frameAtMs = 0;  // the last full read
    OssmHatTuningRegister registers[drive_tuning::registerCount];
};
OssmHatTuning getOssmHatTuning();
// Ask for `value` in `reg` (newest wins). False for a register the tuning
// layer never writes. Never blocks; safe from a state-machine action.
bool requestOssmHatTuning(uint16_t reg, uint16_t value, bool restoring);
// Stop asking for anything in `reg`; the drive keeps what it has.
void cancelOssmHatTuning(uint16_t reg);
#endif

constexpr uint32_t ossmHatFreshnessMs = 250;

// Starts the one task that owns UART2: it finds the servo, reads it, and
// writes the settings that other tasks ask for between two reads. It never
// moves the motor and saves nothing in the servo. Call after pin setup.
void initOssmHat();
bool ossmHatDetected();
// Read-only: whether a HAT is installed, for the serial console and BLE.
// Available on every board, including the ALT.
ossm_hat_presence::Report getOssmHatPresence();
bool readOssmHatTelemetry(OssmHatTelemetry &out);
OssmHatStatus getOssmHatStatus();
// Read-only register 0/1 snapshot, refreshed once a second by the active UART
// owner. False after 2s, on a telemetry gap, or before controls were observed.
bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out);
// What decides whether pulses may be sent, from one moment of the reader. On
// the ALT, whose HAT only adds readings, always a board without a HAT.
step_dir_interlock::Observation getOssmHatInterlockObservation();

// TX/RX/DE remain reserved while discovery/reconnect is running, including
// when no motor answers. IO15 is not connected to the V2.3 HAT and stays free.
bool ossmHatOwnsPin(int pin);

#if !OSSM_HAT_SERIAL_BACKEND
#include "hat_logic.h"

// The ALT board's own reader.
namespace ossm_hat {

// The latest full read of the servo.
struct Telemetry : hat_logic::ServoReading {
    uint32_t sampledMs = 0;  // millis() of the read
};

// Look for the servo and start the reader task. Returns true when the HAT
// answered.
bool begin();
// The HAT answered at boot; it keeps its expansion pins until reboot.
bool isPresent();
// Readings are live. Turns false for good once the servo stops answering.
bool isAnswering();
Telemetry telemetry();
// Measured minus commanded position, in STEP pulses counted the way the
// native stepper frame counts (see services/stepper.h).
int32_t followingErrorPulses();

}  // namespace ossm_hat

#endif
