#pragma once

#include "step_dir_interlock.h"

// What the Error page says when the motor was stopped or may not move. The
// engineering reasons (step_dir_interlock::reason) stay in the serial log and
// the Bluetooth guard report, where support reads them. The customer gets one
// short sentence, one step they can take and a code. No hardware dependencies.
//
// A code keeps its meaning for good. The numbers left out here (G1, G3, G5 to
// G15, G17, B3 and B4) belonged to motion over RS-485, which is gone; don't
// use them for something else.
namespace motor_safety_text {

// The motor may not move, or a step of homing failed, with no reason on
// record any more.
inline const char *unexplained() {
    return "Homing stopped. Restart the OSSM. If it happens again, contact support. Code H0";
}

// A fault stopped the motor. The code is the fault's number. No fault is
// stored, so each text names the step that lets the customer go on.
inline const char *forFault(step_dir_interlock::Fault fault) {
    using step_dir_interlock::Fault;
    switch (fault) {
        case Fault::TelemetryStale:
            return "The motor stopped answering. Turn the motor power off and on, then restart. Code G2";
        case Fault::MonitorNotRunning:
            return "The motor safety check did not start. Restart the OSSM. If it happens again, "
                   "contact support. Code G4";
        case Fault::DriveNotStepDir:
            return "Another device took over the motor. Turn the motor power off and on, then restart. Code G16";
        case Fault::None:
            break;
    }
    return unexplained();
}

// A homing step or a mode was refused because of the state that the servo is
// in. Nothing was moving, and a restart starts over.
inline const char *forState(step_dir_interlock::State state) {
    using step_dir_interlock::State;
    switch (state) {
        case State::MonitorSilent:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B1";
        case State::DriveNotStepDir:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B2";
        case State::HatMissing:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B5";
        case State::NoHat:
        case State::Ready:
            break;
    }
    return unexplained();
}

}  // namespace motor_safety_text
