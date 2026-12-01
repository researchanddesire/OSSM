#pragma once

#include <cstdint>

#include "motor_supply.h"

// Pure decision logic for STEP/DIR motion on a board that may carry an OSSM
// RS-485 HAT. No hardware dependencies — testable on native platform.
//
// Every board drives motion with STEP/DIR pulses. A HAT only reads the drive:
// position, current, supply voltage, alarm and register 0, the drive's control
// mode (0 = STEP/DIR, 1 = RS-485). A drive in RS-485 control ignores pulses
// but counts them, and runs them when control returns to STEP/DIR, so pulses
// are valid only while the drive is in STEP/DIR control.
//
// - No HAT: the board moves on its own sensors, as V1 and a bare V2 do.
// - The HAT owns the bus: only this board talks to the drive, so nothing can
//   change its mode while it moves. Enabling outputs needs a fresh read of
//   register 0 == 0; motion already running continues if the readings stop.
// - The HAT is receive-only: another master, such as the Test Rig's PC guard,
//   shares the bus and can take the drive out of STEP/DIR at any time. Pulses
//   are valid only while that master's reads are fresh and show register 0 == 0.
namespace step_dir_interlock {

struct Observation {
    bool hatDetected = false;
    // Another master was heard on the bus. Latched until reboot.
    bool receiveOnly = false;
    // A coherent alarm/current/voltage/position sample.
    bool telemetryFresh = false;
    // A register 0/1 read from the same telemetry continuity.
    bool controlsFresh = false;
    uint16_t modbusEnable = UINT16_MAX;  // register 0
    uint16_t alarm = 0;
    float supplyVolts = 0;
};

enum class State : uint8_t {
    NoHat,          // the board's own sensors
    StepDir,        // a fresh read shows the drive in STEP/DIR control
    HatSilent,      // the HAT owns the bus but has no fresh readings
    MonitorSilent,  // shared bus: the other master's reads stopped
    DriveInRs485,   // the drive is in RS-485 control and ignores pulses
    DriveAlarm,     // the drive reports a fault alarm
    SupplyVoltage,  // the motor supply is outside motor_supply's window
};

// The AIM's encoder battery warning is not a drive fault.
constexpr uint16_t batteryWarning = 0x10;

inline State evaluate(const Observation &seen) {
    if (!seen.hatDetected) return State::NoHat;
    if (seen.receiveOnly && (!seen.telemetryFresh || !seen.controlsFresh))
        return State::MonitorSilent;
    if (seen.controlsFresh && seen.modbusEnable != 0) return State::DriveInRs485;
    if (seen.telemetryFresh && seen.alarm != 0 && seen.alarm != batteryWarning)
        return State::DriveAlarm;
    if (seen.telemetryFresh && !motor_supply::healthy(seen.supplyVolts))
        return State::SupplyVoltage;
    return seen.controlsFresh ? State::StepDir : State::HatSilent;
}

/// Outputs may be enabled (homing start, mode entry) only in these states.
inline bool mayEnable(State state) {
    return state == State::NoHat || state == State::StepDir;
}

/// Enabled outputs may keep running. Losing the readings of a HAT that owns
/// the bus falls back to the board's sensors: no other master can have
/// changed the drive's mode.
inline bool mayContinue(State state) {
    return mayEnable(state) || state == State::HatSilent;
}

// Codes match the earlier motor guard's, so rig logs and tools stay comparable.
enum class Fault : uint8_t {
    None = 0,
    TelemetryStale = 2,
    Alarm = 6,
    SupplyVoltage = 7,
    DriveNotStepDir = 16,
};

/// The fault to latch when `state` is observed while outputs are enabled.
inline Fault faultWhileEnabled(State state) {
    switch (state) {
        case State::MonitorSilent: return Fault::TelemetryStale;
        case State::DriveInRs485: return Fault::DriveNotStepDir;
        case State::DriveAlarm: return Fault::Alarm;
        case State::SupplyVoltage: return Fault::SupplyVoltage;
        case State::NoHat:
        case State::StepDir:
        case State::HatSilent:
            break;
    }
    return Fault::None;
}

inline const char *reason(const Observation &seen) {
    switch (evaluate(seen)) {
        case State::NoHat: return "No HAT: moving on STEP/DIR with the board's sensors";
        case State::StepDir:
            return seen.receiveOnly ? "Another RS485 master guards the motor; moving on STEP/DIR"
                                    : "Drive is in STEP/DIR control";
        case State::HatSilent: return "No fresh RS485 readings from the drive; using the board's sensors";
        case State::MonitorSilent:
            return "Shared RS485 bus: waiting for the other master's telemetry and control reads";
        case State::DriveInRs485:
            return seen.receiveOnly ? "Shared RS485 bus: the other master holds the drive out of STEP/DIR control"
                                    : "Drive is in RS-485 control; power-cycle the motor";
        case State::DriveAlarm: return "Motor reports an alarm; power-cycle the motor";
        case State::SupplyVoltage: return "Motor supply is outside 18..36 V";
    }
    return "";
}

inline const char *reason(Fault fault) {
    switch (fault) {
        case Fault::None: return "No motor safety fault";
        case Fault::TelemetryStale:
            return "Shared RS485 bus: the other master's reads stopped while the motor was enabled";
        case Fault::Alarm: return "Motor reported an alarm while enabled";
        case Fault::SupplyVoltage: return "Motor supply left 18..36 V while enabled";
        case Fault::DriveNotStepDir: return "Drive left STEP/DIR control while enabled";
    }
    return "Unknown motor safety fault";
}

}  // namespace step_dir_interlock
