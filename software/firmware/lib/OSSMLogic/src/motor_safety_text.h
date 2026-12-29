#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "step_dir_interlock.h"

// What the Error page says when the motor was stopped or may not move. The
// engineering reasons (step_dir_interlock::reason) stay in the serial log and
// the Bluetooth guard report, where support reads them. The customer gets one
// short sentence, one step they can take and a code. No hardware dependencies.
//
// A code keeps its meaning for good. The numbers left out here (G1, G3, G5 to
// G15, G17, B3 and B4) belonged to motion over RS-485, which is gone; don't
// use them for something else. A code that starts with A is the servo's own
// alarm number.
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

// A home that ended for a reason of its own, apart from one that was too slow
// (Strings.h has that text). 7 is noPower().
enum class Homing : uint8_t {
    SupplyTooWeak = 1,     // under 18 V with the carriage at rest
    SettingsNotReset = 2,  // the servo kept a changed gain or output cap
    ForceCapNotReset = 3,
    HatAppeared = 4,       // while the home was being set up without one
    NoReference = 5,       // no reading to tie the home to
    Pressing = 6,          // on something it could not be freed from
    NoStopFound = 8,       // on the whole way
};

inline const char *forHoming(Homing reason) {
    switch (reason) {
        case Homing::SupplyTooWeak:
            return "The motor gets too little power. Use a 24 V power supply, then restart. Code H1";
        case Homing::SettingsNotReset:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code H2";
        case Homing::ForceCapNotReset:
            return "The motor is not ready. Turn the motor power off and on, then restart. Code H3";
        case Homing::HatAppeared:
            return "The motor was not ready yet. Restart the OSSM. If it happens again, contact support. Code H4";
        case Homing::NoReference:
            return "Homing did not finish. Restart the OSSM. If it happens again, contact support. Code H5";
        case Homing::Pressing:
            return "The motor is pressing on something. Turn the motor power off, free the rail, "
                   "then restart. Code H6";
        case Homing::NoStopFound:
            // The power goes off first: a motor that presses on the front stop
            // since before the home lets go of it only then.
            return "No end stop found. Turn the motor power off, check the wiring, then restart. Code H8";
    }
    return unexplained();
}

// The board reads next to no motor supply (services/boardSupply.h). Shown in
// place of any other text: a motor without power looks like most other faults.
inline const char *noPower() {
    return "The motor has no power. Plug in the power supply, then restart. Code H7";
}

// The page of a servo that stopped answering, on an OSSM that can go on
// without its readings (pages::withoutHatOffered). The Force Limit is made of
// those readings, so the page says what is given up. The code stays that of
// `text`, the one the page would show without the offer.
constexpr std::size_t offerTextSize = 128;
inline void withOffer(const char *text, char *out, std::size_t size) {
    const char *code = std::strstr(text, "Code ");
    std::snprintf(out, size,
                  "The motor stopped answering. Turn it off and on, or go on without the force "
                  "limit. %s", code != nullptr ? code : "");
}

// The servo stopped with an alarm of its own (register 0x0E). The code is the
// alarm's number; docs/drive-guard.md says what each one means. Turning the
// motor off and on clears them all. The one for a supply that went too high
// would come back in play.
constexpr std::size_t alarmTextSize = 112;
inline void forAlarm(uint16_t alarm, char *text, std::size_t size) {
    constexpr uint16_t overVoltage = 0x15;
    std::snprintf(text, size,
                  alarm == overVoltage
                      ? "The motor's power went too high. Turn it off and on, then play slower or use a "
                        "bigger supply. Code A%02X"
                      : "The motor stopped with an alarm. Turn its power off and on, then restart. Code A%02X",
                  static_cast<unsigned>(alarm));
}

}  // namespace motor_safety_text
