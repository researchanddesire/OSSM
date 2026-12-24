#pragma once

#include <cstdint>
#include <type_traits>
#include "homing_session.h"
#include "step_dir_interlock.h"

// The one way to the motor on every board. Motion is STEP/DIR pulses. When
// they are allowed is decided in step_dir_interlock.h, and who may send them
// in motor_authority_logic.h; this service applies both to the pins.

using MotorHomingTicket = homing_session::Ticket;

MotorHomingTicket beginMotorHomingSession();
bool motorHomingTicketCurrent(MotorHomingTicket ticket);
bool motorHomingSessionActive();
bool completeMotorHomingSession(MotorHomingTicket ticket);
// Revokes first and asserts ENA HIGH immediately; flushes the pulses already
// queued before returning. Does not clear a fault.
void cancelMotorHomingSession();
using MotorHomingAction = bool (*)(void *);
bool runMotorHomingCommand(MotorHomingTicket, MotorHomingAction, void *);
// Only bounded, nonblocking state publication belongs in this critical section.
bool commitMotorHomingState(MotorHomingTicket, MotorHomingAction, void *);
template <class Action>
bool runMotorHomingCommand(MotorHomingTicket ticket, Action &&action) {
    return runMotorHomingCommand(ticket, [](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}
template <class Action>
bool commitMotorHomingState(MotorHomingTicket ticket, Action &&action) {
    return commitMotorHomingState(ticket, [](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}

struct MotorSafetyStatus {
    // Pulses are allowed now.
    bool ready = false;
    // ENA is LOW. Always true on the OSSM ALT, which has no ENA line.
    bool outputsEnabled = false;
    // A fault took the motor away until resetMotorSafetyAfterReview().
    bool latched = false;
    step_dir_interlock::Fault fault = step_dir_interlock::Fault::None;
    step_dir_interlock::State interlock = step_dir_interlock::State::NoHat;
    bool hatDetected = false;
    // The HAT only listens: another master polls the servo and guards it.
    bool receiveOnly = false;
    uint64_t controlRevision = 0;
};

void initMotorSafety();
MotorSafetyStatus getMotorSafetyStatus();
bool motorSafetyEventCurrent(uint64_t revision);
// Why the motor may not move, or what watches it while it may.
const char *motorSafetyReason();
// That reason (serial log, Bluetooth guard report) and the Error page text for
// it (lib/OSSMLogic/src/motor_safety_text.h), from one look at the servo so
// both describe the same moment.
struct MotorSafetyTexts {
    const char *reason;
    const char *customer;
    // The servo's readings stopped, or none are fresh (ErrorState::motorSilent).
    bool motorSilent;
};
MotorSafetyTexts motorSafetyTexts();
bool motorSafetyCanEnableOutputs();
bool enableMotorSafetyOutputs();
bool enableMotorSafetyHomingOutputs(MotorHomingTicket ticket);
// A play mode starts to use the motor, until the next stop. A refusal by the
// interlock leaves its text in errorState for the page that shows it.
bool motorSafetyBeginNormalOperation(uint64_t expectedRevision);
// OTA and maintenance: stop the motor. Never enables it or clears a fault.
void disarmMotorSafety();
// Explicit operator review only. Stops the motor, and clears a latched fault
// once a HAT has shown it standing still.
bool resetMotorSafetyAfterReview();

bool runMotorPatternCommand(uint64_t owner, MotorHomingAction action, void *context);
template <class Action>
bool runMotorPatternCommand(uint64_t owner, Action &&action) {
    return runMotorPatternCommand(owner, [](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}

// Called in a stopped menu action, before flash I/O. Verifies that nothing
// moves, by the HAT's feedback where there is one.
bool runStoppedMotorStorage(MotorHomingAction action, void *context);
template <class Action> bool runStoppedMotorStorage(Action &&action) {
    return runStoppedMotorStorage([](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}
