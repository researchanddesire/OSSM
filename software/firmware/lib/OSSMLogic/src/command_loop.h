#pragma once

#include <cstdint>

// How the Bluetooth loop serves its clients: pure logic, tested on the native
// platform.
//
// The loop used to look for a command a thousand times a second, and spent up
// to 5 % of its core on finding none. Now a command wakes it. The wake-up is
// only the fast way: the loop never sleeps longer than kLongestSleepMs, so a
// Stop whose wake-up got lost would still run, that much later.
namespace command_loop {

constexpr uint32_t kLongestSleepMs = 10;
// How often the machine's state is compared with what the clients last heard.
constexpr uint32_t kCompareEveryMs = 20;

// Puts a command behind the ones that wait. A Stop always gets in: without room
// it takes the place of all of them.
template <class Queue, class Command>
bool put(Queue &queue, const Command &command, bool isStop) {
    if (queue.push(command)) return true;
    if (!isStop) return false;
    queue.replaceAll(command);
    return true;
}

// One pass: the commands that wait, the oldest first, then the state, then
// sleep. The port is the hardware's side:
//   bool runNext()                 runs the oldest command; false without one
//   void pause()                   gives the tasks below this one a turn
//   uint32_t nowMs()
//   bool stateKnown()              false until the clients have heard a state
//   void compareState(uint32_t)    at that time
//   void sleep(uint32_t ms)        until then, or until a command wakes it
template <class Port>
void pass(Port &port, uint32_t &comparedAtMs) {
    bool ran = false;
    while (port.runNext()) {
        ran = true;
        port.pause();
    }
    const uint32_t now = port.nowMs();
    if (ran || !port.stateKnown() || now - comparedAtMs >= kCompareEveryMs) {
        comparedAtMs = now;
        port.compareState(now);
    }
    // Never 0: the tasks below this one need their turn here, too.
    const uint32_t since = port.nowMs() - comparedAtMs;
    const uint32_t left = since < kCompareEveryMs ? kCompareEveryMs - since : 1;
    port.sleep(left < kLongestSleepMs ? left : kLongestSleepMs);
}

}  // namespace command_loop
