#pragma once

#include <cstdint>

#include "ossmHatPresence.h"
#include "step_dir_interlock.h"

#if defined(ESP_PLATFORM) || defined(ARDUINO_ARCH_ESP32)
#include "sdkconfig.h"
#endif

// Both boards move on STEP/DIR and only read the drive. The classic ESP32 V2
// decodes its HAT's bus in ossmHat.cpp, including another master's traffic;
// the S3 ALT board polls its on-board RS-485 servo in ossmHatAlt.cpp.
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(OSSM_ALT)
#define OSSM_HAT_CLASSIC_DRIVER 1
#else
#define OSSM_HAT_CLASSIC_DRIVER 0
#endif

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
    uint32_t updatedAtMs = 0;
    uint32_t sequence = 0;
    // Changes after any telemetry gap longer than freshness. Position
    // references must bind to this epoch even if no getter observed the gap.
    uint32_t continuity = 0;
};

struct OssmHatStatus {
    // Detection is latched after a complete valid sample. Stale readings
    // after an outage are reported as not fresh, never as a missing HAT.
    bool detected = false;
    bool fresh = false;
    // Another master was heard: receive-only until reboot.
    bool passive = false;
    bool discoveryComplete = false;
    uint32_t baudRate = 0;
    uint32_t ageMs = UINT32_MAX;
    uint32_t validFrames = 0;
    uint32_t crcErrors = 0;
    // Measured accepted coherent samples over the last second.
    float sampleRateHz = 0;
    uint32_t sampleWindowMs = 0;
    uint16_t sampleCount = 0;
    bool startupReady = false;
};

// Registers 0 (control mode: 0 = STEP/DIR, 1 = RS-485) and 1 (RS-485 output).
struct OssmHatControlSnapshot {
    bool valid = false;
    uint16_t modbusEnable = UINT16_MAX;
    uint16_t outputEnable = UINT16_MAX;
    uint32_t updatedAtMs = 0;
    uint32_t continuity = 0;
};

// Verbatim FC03 response covering registers 0x00 through 0x19, including its
// CRC. The observation time uses the device uptime clock.
struct OssmHatDriveConfig {
    uint8_t frame[57] = {};
    uint32_t observedAtMs = 0;
    uint32_t continuity = 0;
};

constexpr uint32_t ossmHatFreshnessMs = 250;

// Starts the HAT reader. It only ever sends FC03 register reads.
void initOssmHat();
bool ossmHatDetected();
// Whether a HAT is installed, for the serial console and BLE. Available on
// every board, including the ALT.
ossm_hat_presence::Report getOssmHatPresence();
bool readOssmHatTelemetry(OssmHatTelemetry &out);
OssmHatStatus getOssmHatStatus();
// Register 0/1 snapshot, refreshed every 100 ms while the HAT owns the bus,
// or as often as another master reads it. False after 2 s, on a telemetry
// gap, or before controls were observed.
bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out);
// The interlock's view of the drive, captured from one publication.
step_dir_interlock::Observation getOssmHatInterlockObservation();
// True for expansion pins the HAT is using.
bool ossmHatOwnsPin(int pin);

#if OSSM_HAT_CLASSIC_DRIVER
bool readOssmHatDriveConfig(OssmHatDriveConfig &out);

// Device processing timestamps, independently sampled for fault diagnosis.
// They do not assert when a byte reached the UART pins.
struct OssmHatRxProgress {
    uint32_t pollAtMs, byteAtMs, publishAtMs, bytesSinceSample, crcSinceSample;
};
OssmHatRxProgress getOssmHatRxProgress();
#else
#include "hat_logic.h"

// The ALT board's servo readings for motor::, anchored to the STEP pulse
// count that ossmHatAlt.cpp observes.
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
