#ifndef OSSM_COMMUNICATION_MOTION_LINK_H
#define OSSM_COMMUNICATION_MOTION_LINK_H

#include <cstdint>
#include <string>

// Which BLE connection is driving motion, and whether a disconnect must
// stop it. Several centrals can be connected at once (a RADR plus the RAD
// App or the dashboard). Motion used to stop only when the last one left,
// so a RADR that dropped while the app stayed connected left the OSSM
// running at the RADR's speed with nobody holding the controls.
namespace motion_link {

constexpr uint16_t kNoConnection = 0xffff;

// Commands that start or change motion, which ends a running drawn pattern.
// Stops (go:menu) and network jobs are none. Neither are the force limit and
// the stiffness: they only shape what the driving link asked for, so a second
// controller can set them without braking a drawn pattern.
inline bool isMotionCommand(const std::string &command) {
    return command == "go:strokeEngine" || command == "go:simplePenetration" ||
           command == "go:streaming" || command == "go:warmUp" ||
           (command.rfind("set:", 0) == 0 && command.rfind("set:wifi:", 0) != 0 &&
            command.rfind("set:force:", 0) != 0 && command.rfind("set:stiffness:", 0) != 0) ||
           command.rfind("stream:", 0) == 0;
}

// The text command that stops: a speed of zero. The parser takes "00" and "000"
// as well.
inline bool isZeroSpeed(const std::string &command) {
    return command.rfind("set:speed:0", 0) == 0 && command.find_first_not_of('0', 10) == std::string::npos;
}

// The motion commands that make their sender the one that drives: a mode, a
// target and a speed above zero. Depth, stroke, sensation, pattern and buffer
// only shape a motion. If they took it, a client that changed the depth would
// own a speed that another one had set, and that speed would go on when the
// client that set it is gone.
inline bool takesMotion(const std::string &command) {
    if (!isMotionCommand(command) || isZeroSpeed(command)) return false;
    return command.rfind("set:", 0) != 0 || command.rfind("set:speed:", 0) == 0;
}

class Owner {
  public:
    // A motion command arrived on `connection` (kNoConnection when the
    // sender is unknown, which clears ownership).
    void onMotionCommand(uint16_t connection) { owner_ = connection; }

    // A speed arrived on `connection`. Zero is a stop. Every client may send
    // it, also while another one drives, and it leaves the motion with the one
    // that drives: when the client that only stopped it goes, nothing changes.
    void onSpeed(uint16_t connection, float speed) {
        if (speed != 0) onMotionCommand(connection);
    }

    // Legacy text and stock motion requests do not authorize continuing a
    // leased drawn loop. Menu, a speed of zero and a setting stop it without
    // claiming motion. True when `connection` drives from now on.
    template<class StopPattern>
    bool takeCommand(uint16_t connection, const std::string &command, StopPattern stop) {
        if (isMotionCommand(command) || command == "go:menu") stop();
        if (!takesMotion(command)) return false;
        onMotionCommand(connection);
        return true;
    }

    // `connection` is gone and `remaining` links stay. True when motion
    // must stop: no link is left, or the one that went commanded motion last.
    bool onDisconnect(uint16_t connection, int remaining) {
        const bool wasOwner = owner_ != kNoConnection && owner_ == connection;
        if (wasOwner || remaining <= 0) owner_ = kNoConnection;
        return remaining <= 0 || wasOwner;
    }

    uint16_t owner() const { return owner_; }

  private:
    uint16_t owner_ = kNoConnection;
};

}  // namespace motion_link

#endif  // OSSM_COMMUNICATION_MOTION_LINK_H
