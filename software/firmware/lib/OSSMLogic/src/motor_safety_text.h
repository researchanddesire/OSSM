#pragma once

#include <cstdint>

#include "motor_guard_logic.h"
#include "shared_bus_logic.h"

// What the Error page says when the motor guard stops a machine or refuses a
// homing step. The engineering reasons (motor_guard::reason,
// shared_bus::reason) stay in the serial log and the Bluetooth guard report,
// where support reads them. The customer gets one short sentence, one step
// they can take and a code. No hardware dependencies.
namespace motor_safety_text {

// A latched guard fault is stored in flash once the motor is stopped and
// tripped again at the next boot. Only a reviewed reset over Bluetooth clears
// it, so restarting never helps: every text sends the customer to support.
// The code is the fault's stored value (G1 to G17); any other value is G0.
inline const char *forFault(motor_guard::Fault fault) {
    using motor_guard::Fault;
    switch (fault) {
        case Fault::InvalidTelemetry:
            return "Motor safety stop: the motor sent bad readings. Contact support. Code G1";
        case Fault::TelemetryStale:
            return "Motor safety stop: the motor stopped reporting. Contact support. Code G2";
        case Fault::TelemetryRate:
            return "Motor safety stop: the motor reports too slowly. Contact support. Code G3";
        case Fault::ObserverDelayed:
            return "Motor safety stop: the safety check fell behind. Contact support. Code G4";
        case Fault::ContinuityChanged:
            return "Motor safety stop: the motor lost its position. Contact support. Code G5";
        case Fault::Alarm:
            return "Motor safety stop: the motor reported an alarm. Contact support. Code G6";
        case Fault::SupplyVoltage:
            return "Motor safety stop: motor power is out of range. Contact support. Code G7";
        case Fault::OverCurrent:
            return "Motor safety stop: the motor drew too much current. Contact support. Code G8";
        case Fault::UnexpectedLoad:
            return "Motor safety stop: something pressed on the motor. Contact support. Code G9";
        case Fault::HomingSpeed:
            return "Motor safety stop: homing moved too fast. Contact support. Code G10";
        case Fault::ContactTooLong:
            return "Motor safety stop: homing pressed too long. Contact support. Code G11";
        case Fault::RepeatedContact:
            return "Motor safety stop: the end of travel was hit again. Contact support. Code G12";
        case Fault::HomingSequence:
            return "Motor safety stop: homing went wrong. Contact support. Code G13";
        case Fault::UncalibratedMotion:
            return "Motor safety stop: motion before homing. Contact support. Code G14";
        case Fault::TravelBounds:
            return "Motor safety stop: the motor neared the end of travel. Contact support. Code G15";
        case Fault::StopPathUnverified:
            return "Motor safety stop: the stop could not be checked. Contact support. Code G16";
        case Fault::HomingProgress:
            return "Motor safety stop: the motor did not move while homing. Contact support. Code G17";
        case Fault::None:
            break;
    }
    return "Motor safety stop. Contact support. Code G0";
}

// Why the guard refused a homing step without storing a fault. Nothing is
// kept, so a restart starts over.
enum class Refusal : uint8_t {
    MonitorSilent,          // B1: no fresh telemetry or control reads
    DriveNotStepDir,        // B2: the drive is out of STEP/DIR control
    BusOwnedElsewhere,      // B3: another RS-485 master owns the bus
    SerialStopUnqualified,  // B4: serial motion without a qualified stop
    FeedbackNotReady,       // B5: no fresh feedback or verified stopped output
    Unexplained,            // H0: a step failed with no refusal on record
};

inline const char *forRefusal(Refusal refusal) {
    switch (refusal) {
        case Refusal::MonitorSilent:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B1";
        case Refusal::DriveNotStepDir:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B2";
        case Refusal::BusOwnedElsewhere:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B3";
        case Refusal::SerialStopUnqualified:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B4";
        case Refusal::FeedbackNotReady:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code B5";
        case Refusal::Unexplained:
            break;
    }
    return "Homing stopped. Restart the OSSM. If it happens again, contact support. Code H0";
}

// A shared bus that lets pulses through (Ready) or does not apply (NotShared)
// is no refusal of its own.
inline Refusal refusalFor(shared_bus::Interlock state) {
    switch (state) {
        case shared_bus::Interlock::MonitorSilent: return Refusal::MonitorSilent;
        case shared_bus::Interlock::DriveNotStepDir: return Refusal::DriveNotStepDir;
        case shared_bus::Interlock::Ready:
        case shared_bus::Interlock::NotShared: break;
    }
    return Refusal::Unexplained;
}

}  // namespace motor_safety_text
