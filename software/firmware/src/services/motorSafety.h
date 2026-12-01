#pragma once

#include <cstdint>
#include <type_traits>
#include "homing_session.h"

using MotorHomingTicket = homing_session::Ticket;

MotorHomingTicket beginMotorHomingSession();
bool motorHomingTicketCurrent(MotorHomingTicket ticket);
bool motorHomingSessionActive();
bool completeMotorHomingSession(MotorHomingTicket ticket);
// Revokes first and asserts ENA HIGH immediately; flushes queued stepper
// commands before returning. Does not clear a latched fault.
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
    // Outputs may be enabled now (lib/OSSMLogic/src/step_dir_interlock.h).
    bool ready = false;
    bool outputsEnabled = false;
    bool latched = false;
    uint8_t fault = 0;      // step_dir_interlock::Fault
    uint8_t interlock = 0;  // step_dir_interlock::State
    bool hatDetected = false;
    bool receiveOnly = false;
    uint64_t controlRevision = 0;
};

void initMotorSafety();
MotorSafetyStatus getMotorSafetyStatus();
bool motorSafetyEventCurrent(uint64_t revision);
const char *motorSafetyReason();
// Disabled outputs may be enabled, or enabled outputs may keep running.
bool motorSafetyCanEnableOutputs();
bool enableMotorSafetyOutputs();
bool enableMotorSafetyHomingOutputs(MotorHomingTicket ticket);
bool motorSafetyBeginHomingPass(MotorHomingTicket ticket);
// Mode entry. A refusal leaves the reason in errorState for the error page.
bool motorSafetyBeginNormalOperation(uint64_t expectedRevision);
// OTA/maintenance and emergency stops: cancel, stop pulses and raise ENA.
void disarmMotorSafety();
// Explicit operator review only: clears a latched fault once pulses stopped.
bool resetMotorSafetyAfterReview();

bool runMotorPatternCommand(uint64_t owner, MotorHomingAction action, void *context);
template <class Action>
bool runMotorPatternCommand(uint64_t owner, Action &&action) {
    return runMotorPatternCommand(owner, [](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}

// Called in a stopped menu action. Verifies stationary feedback when the HAT
// supplies it before flash I/O.
bool runStoppedMotorStorage(MotorHomingAction action, void *context);
template <class Action> bool runStoppedMotorStorage(Action &&action) {
    return runStoppedMotorStorage([](void *context) {
        return (*static_cast<typename std::remove_reference<Action>::type *>(context))();
    }, &action);
}
