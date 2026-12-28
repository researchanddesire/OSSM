#ifndef OSSM_COMMUNICATION_TEXT_COMMANDS_H
#define OSSM_COMMUNICATION_TEXT_COMMANDS_H

#include <cstdint>
#include <cstring>
#include <string>

#include "motion_link.h"

// Text commands (go:/set:/stream:) wait in a queue until the Bluetooth loop
// takes them. When another client takes the motion over, the speeds that still
// wait are void. A stop among them is not: a speed of zero counts from every
// client, so it is applied at once instead of being forgotten.
//
// No hardware dependencies, so it is tested natively. Call all of it with the
// motion ownership locked. `setSpeed(0)` sets the remote speed.
namespace motion_link {

/// Forgets the speeds that wait. True when a stop was among them.
template<class Queue>
bool dropWaitingSpeeds(Queue &queue) {
    bool stop = false;
    queue.removeIf([&](const auto &command) {
        if (std::strncmp(command.c_str(), "set:speed:", 10) != 0) return false;
        if (isZeroSpeed(command.c_str())) stop = true;
        return true;
    });
    return stop;
}

/// `connection` sends `command`. Call it before Owner::takeCommand().
template<class Queue, class SetSpeed>
void beforeTakeover(const Owner &owner, Queue &queue, uint16_t connection, const std::string &command,
                    SetSpeed setSpeed) {
    if (owner.owner() == connection || !takesMotion(command)) return;
    if (dropWaitingSpeeds(queue)) setSpeed(0);
}

/// Appends a text command. False when the queue is full: then nothing changes.
/// go:menu always finds a place.
template<class Text, class Queue, class SetSpeed>
bool enqueueText(const Owner &owner, Queue &queue, uint16_t connection, const std::string &command,
                 SetSpeed setSpeed) {
    if (command != "go:menu" && queue.size() >= Queue::capacity) return false;
    beforeTakeover(owner, queue, connection, command, setSpeed);
    const Text value(command.c_str());
    if (!queue.push(value)) {
        if (command != "go:menu") return false;
        queue.replaceAll(value);
    }
    return true;
}

}  // namespace motion_link

#endif  // OSSM_COMMUNICATION_TEXT_COMMANDS_H
