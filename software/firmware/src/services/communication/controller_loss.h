#ifndef OSSM_COMMUNICATION_CONTROLLER_LOSS_H
#define OSSM_COMMUNICATION_CONTROLLER_LOSS_H

#include <cstdint>

#include "app_speed.h"
#include "disconnect_speed.h"
#include "knob_limit.h"
#include "motion_link.h"

// What the machine does when the client that drives it is gone. No hardware
// dependencies, so it is tested natively.
//
// A client is gone in two ways:
//  - Its connection drops.
//  - The connection stays up and nobody answers any more, for example because
//    the page that drives the OSSM froze. A client that wants to be covered
//    against that takes the control lease with "onExpiry":"stop"; the lease
//    then runs out when it no longer renews it.
//
// Both take this one path: the speed goes to zero, then the machine goes to
// its menu, as remote_request::menuRequest allows. So a homing run goes on,
// and nothing starts one: the page after a belt slip stays as it is.
namespace motion_link {

/// How a client went.
enum class Gone { LinkDropped, LeaseRanOut };

/// The speed limit that the client set (app_speed.h) and its wish to have the
/// speed without the knob (knob_limit.h) end with its connection. A client that
/// only went quiet is still connected and may drive again without a new
/// connection, so it keeps both. Neither moves the machine: it has stopped, and
/// the next mode starts at zero.
inline void forgetSpeedRules(Gone how, uint16_t connection, app_speed::Limit &limit,
                             knob_limit::Requests &requests) {
    if (how == Gone::LeaseRanOut) return;
    limit.left(connection);
    requests.disconnected(connection);
}

/// What is left for the caller, after it has let go of the ownership lock.
enum class AfterLoss {
    KeepGoing,       // another client drives, or the motion is not this one's
    Menu,            // ask for the menu now
    MenuAfterBrake,  // a drawn pattern still brakes along its path: ask then
};

/// The client on `connection` is gone and `others` stay connected. Call it
/// with the motion ownership locked. `machine` gives:
///   bool dropQueuedSpeeds()         forget speeds that wait; was a stop among them?
///   void setSpeed(float)            the remote speed
///   std::optional<float> remoteSpeed(), float speed()   what is set and applied
///   bool brakeDrawnPattern()        true while a client's drawing still brakes
template<class Machine>
AfterLoss controllerGone(Owner &owner, DisconnectSpeed &ramp, uint16_t connection, int others,
                         uint32_t now, Machine &&machine) {
    if (!owner.onDisconnect(connection, others)) return AfterLoss::KeepGoing;
    if (machine.dropQueuedSpeeds()) machine.setSpeed(0);
    const bool braking = machine.brakeDrawnPattern();
    if (ramp.start(now, machine.speed(), machine.remoteSpeed())) machine.setSpeed(0);
    return braking ? AfterLoss::MenuAfterBrake : AfterLoss::Menu;
}

}  // namespace motion_link

#endif  // OSSM_COMMUNICATION_CONTROLLER_LOSS_H
