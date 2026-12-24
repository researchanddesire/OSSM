#pragma once

#include <cstdint>

#include "homing_session.h"
#include "step_dir_interlock.h"

// Who may use the motor now, and the fault that took it from them.
// No hardware dependencies: testable on the native platform.
//
// One home or one play mode uses the motor at a time. A home holds a ticket, a
// mode holds the control revision it began with, and every stop ends both by
// moving the revision on. A task that was still on its way when the stop came
// therefore cannot act for the run that was stopped.
//
// A fault (step_dir_interlock.h) takes the motor away from whoever uses it, and
// nobody gets it back until a person has looked at the machine.
//
// The caller holds one lock around every call and takes the observation it
// passes in under that same lock. A look taken before could otherwise stop a
// motor that was enabled after it, and a stop could slip in between the look
// and the enable.
namespace motor_authority {

using homing_session::Ticket;
using step_dir_interlock::Fault;
using step_dir_interlock::Observation;

class Authority {
  public:
    uint64_t revision() const { return revision_; }
    bool current(uint64_t revision) const { return revision == revision_; }
    Fault fault() const { return fault_; }

    // Nobody may use the motor before the task that watches it runs.
    void monitorStarted() {
        if (fault_ == Fault::MonitorNotRunning) fault_ = Fault::None;
    }

    // STEP pulses may be sent, and an enabled motor may stay enabled.
    bool mayMove(const Observation &seen) const {
        return fault_ == Fault::None &&
               step_dir_interlock::pulsesAllowed(step_dir_interlock::evaluate(seen));
    }
    // ENA may be lowered for a play mode, or for the home that holds `ticket`.
    // Not while a stop is still flushing the pulses of what it ended.
    bool mayEnable(const Observation &seen) const {
        return mayMove(seen) && !home_.active() && !stopping();
    }
    bool mayEnable(const Observation &seen, Ticket ticket) const {
        return mayMove(seen) && home_.accepts(ticket) && !stopping();
    }

    Ticket beginHome() {
        ++revision_;
        return home_.begin();
    }
    bool homing() const { return home_.active(); }
    bool holds(Ticket ticket) const { return fault_ == Fault::None && home_.accepts(ticket); }
    // The home is done. The revision stays: nothing was stopped.
    bool completeHome(Ticket ticket) {
        if (!holds(ticket)) return false;
        home_.cancel();
        return true;
    }

    // A mode that asked with an older revision has been stopped meanwhile.
    bool beginPlay(uint64_t revision, const Observation &seen) {
        if (!current(revision) || !mayMove(seen)) return false;
        play_ = revision;
        return true;
    }

    // A home or a mode is using the motor.
    bool inUse() const { return home_.active() || play_ == revision_; }

    // Ends whatever uses the motor; true when that was a home. The caller
    // raises ENA, flushes the pulses and then calls finishStop().
    bool beginStop() {
        ++revision_;
        const bool home = home_.active();
        home_.beginCancel();
        return home;
    }
    void finishStop() { home_.finishCancel(); }
    bool stopping() const { return !home_.commandsReady(); }

    // Every few milliseconds, with ENA as it is now. Returns the fault that
    // this look latched, and None for as long as it only stays latched.
    Fault watch(const Observation &seen, bool enabled) {
        const Fault found = fault_ == Fault::None && enabled
            ? step_dir_interlock::faultWhileEnabled(seen, inUse())
            : Fault::None;
        if (found != Fault::None) fault_ = found;
        // Also ends a home that is asked for while a fault is latched. A
        // mode's revision stays current, so that the fault can be shown in it.
        if (fault_ != Fault::None && home_.active()) {
            ++revision_;
            home_.cancel();
        }
        return found;
    }

    void trip(Fault fault) {
        if (fault_ == Fault::None) fault_ = fault;
    }

    // After a person's review of the stop that `revision` stands for. Refused
    // when the motor was asked for or stopped since. A missing monitor needs a
    // restart: no review can bring it back.
    bool reset(uint64_t revision) {
        if (!current(revision) || fault_ == Fault::MonitorNotRunning) return false;
        fault_ = Fault::None;
        ++revision_;
        return true;
    }

  private:
    homing_session::Gate home_;
    uint64_t revision_ = 0;
    uint64_t play_ = UINT64_MAX;
    Fault fault_ = Fault::MonitorNotRunning;
};

}  // namespace motor_authority
