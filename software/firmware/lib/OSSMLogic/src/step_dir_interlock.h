#pragma once

#include <cstdint>

// Decides whether an OSSM may send STEP pulses and keep its motor enabled.
// No hardware dependencies: testable on the native platform.
//
// Every board moves its motor with STEP/DIR pulses. An OSSM HAT adds readings
// of the servo over RS-485, and with them one condition: pulses are allowed
// only while the servo answers and reports STEP/DIR control (register 0 == 0).
// A servo in RS-485 control counts pulses without running them and runs them
// all when control is handed back, so a pulse sent to it is a move later on.
//
// The HAT either polls the servo itself, as the bus's one master, or listens
// to another master that does, such as the Test Rig's independent guard.
// Modbus RTU has no arbitration, so it then stays receive-only until reboot.
// The readings are the same in both cases and so is the condition.
namespace step_dir_interlock {

struct Observation {
    bool hatDetected = false;
    // Another master was heard on the bus. Latched until reboot.
    bool receiveOnly = false;
    // This board does not move without its HAT.
    bool hatRequired = false;
    // A coherent position/current/voltage/alarm sample (at most 250 ms old).
    bool telemetryFresh = false;
    // Registers 0 and 1 (at most 2 s old), read in the same run of telemetry.
    // Telemetry alone leaves register 0 out and cannot show who has control.
    bool controlsFresh = false;
    // Register 0: 0 = STEP/DIR control, 1 = RS-485 control.
    uint16_t modbusEnable = UINT16_MAX;
};

enum class State : uint8_t {
    NoHat,            // no servo readings: the board's own sensors do the work
    HatMissing,       // a HAT is required here and none has answered
    Ready,            // the servo answers and is in STEP/DIR control
    MonitorSilent,    // its telemetry or its control reads stopped
    DriveNotStepDir,  // it answers, and STEP/DIR does not control it
};

// What stopped the motor. The numbers are those of the guard that used to
// watch serial motion, so logs and the Test Rig's tools read the same.
enum class Fault : uint8_t {
    None = 0,
    TelemetryStale = 2,
    MonitorNotRunning = 4,
    DriveNotStepDir = 16,
};

inline State evaluate(const Observation &seen) {
    if (!seen.hatDetected) return seen.hatRequired ? State::HatMissing : State::NoHat;
    if (!seen.telemetryFresh || !seen.controlsFresh) return State::MonitorSilent;
    return seen.modbusEnable == 0 ? State::Ready : State::DriveNotStepDir;
}

// STEP pulses and the ENA output may be used only in these states.
inline bool pulsesAllowed(State state) {
    return state == State::NoHat || state == State::Ready;
}

// Whether a motor that is enabled has to be stopped now, and why.
//
// On a shared bus always: the other master stops the motor by taking it out of
// STEP/DIR control. On this board's own bus while a home or a mode is using
// the motor. Between them the servo only holds its place, and one that stops
// answering there was switched off or unplugged: nothing is moving, and the
// next mode homes first (home_reference_logic.h).
inline Fault faultWhileEnabled(const Observation &seen, bool motorInUse) {
    if (!seen.receiveOnly && !motorInUse) return Fault::None;
    switch (evaluate(seen)) {
        case State::MonitorSilent: return Fault::TelemetryStale;
        case State::DriveNotStepDir: return Fault::DriveNotStepDir;
        case State::NoHat:
        case State::HatMissing:
        case State::Ready: break;
    }
    return Fault::None;
}

// For the serial log and the Bluetooth guard report. The Error page has texts
// of its own (motor_safety_text.h).
inline const char *reason(State state, bool sharedBus) {
    switch (state) {
        case State::NoHat: return "Board without an OSSM HAT";
        case State::HatMissing:
            return "OSSM HAT not found. Check motor power and RS485.";
        case State::Ready:
            return sharedBus ? "Another RS485 master guards the motor; moving on STEP/DIR"
                             : "OSSM HAT monitors the motor; moving on STEP/DIR";
        case State::MonitorSilent:
            return sharedBus
                ? "Shared RS485 bus: waiting for the other master's telemetry and control reads"
                : "OSSM HAT feedback lost. Check motor power and RS485.";
        case State::DriveNotStepDir:
            return sharedBus
                ? "Shared RS485 bus: the other master holds the drive out of STEP/DIR control"
                : "Motor is under RS485 control. Turn the motor power off and on.";
    }
    return "";
}

inline const char *reason(Fault fault, bool sharedBus) {
    switch (fault) {
        case Fault::None: return "No motor fault";
        case Fault::TelemetryStale:
            return "OSSM HAT feedback lost. Check motor power and RS485.";
        case Fault::MonitorNotRunning:
            return "Motor monitor could not start. Turn the OSSM off and on.";
        case Fault::DriveNotStepDir:
            return sharedBus
                ? "The other RS485 master took the motor out of STEP/DIR control"
                : "Motor went under RS485 control. Turn the motor power off and on.";
    }
    return "";
}

}  // namespace step_dir_interlock
