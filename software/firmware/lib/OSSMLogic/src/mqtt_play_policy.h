#pragma once

#include <cstdint>
#include <cstring>

// When the OSSM holds a broker session. Pure logic, tested on the native
// platform; services/communication/mqtt.cpp supplies the client, the timers
// and the heap checks.
//
// The broker carries what a play session produces: the Stroke Engine state of
// a paired OSSM, and the record of which firmware is running. Nothing is sent
// to the OSSM over it (it subscribes to no topic). In the menu the session
// only held internal RAM: the client's task stack and its TLS session. So the
// client runs while a play mode is open and for a short time after it.
namespace mqtt_play {

// How long the session is kept after the last play mode closed. A handshake
// takes 28 to 34 KB of internal RAM for a few seconds, so going back to the
// menu to change mode, or homing again after an emergency stop, must not end
// one session and begin another. It stays under the minute between two
// pairing-status looks, so the next look finds the RAM back.
constexpr uint32_t kGraceMs = 45000;

inline bool startsWith(const char *text, const char *prefix) {
    return std::strncmp(text, prefix, std::strlen(prefix)) == 0;
}

// Whether a state of the machine is a play mode that wants the broker:
// Stroke Engine and Simple Penetration, from their preflight page on.
// Streaming is left out. It publishes nothing, a central is always linked
// while it runs, and a handshake beside it takes the RAM and the radio
// core's time a stream or a drawn pattern depends on (mqtt.cpp already holds
// a reconnect back for a drawn pattern). A session that is still open from a
// mode played just before is kept, not ended, when streaming opens.
inline bool wantsBroker(const char *state) {
    if (state == nullptr) return false;
    return startsWith(state, "strokeEngine") || startsWith(state, "simplePenetration");
}

// Streaming neither asks for a session nor ends the wait for one.
inline bool keepsBroker(const char *state) {
    return state != nullptr && startsWith(state, "streaming");
}

// The play window: open from the first play state to kGraceMs after the
// last. A session is started only while a play mode is open (inPlay); the
// grace time keeps one that exists and starts none, so a session lost in
// the menu, or stopped there for a homing run or a TLS job, stays down.
// Not thread-safe; its owner serialises the calls. Times are millis(), which
// wraps after 49 days.
class Window {
   public:
    // A state change. True when what the client should do may have changed
    // (play began, or the grace time began).
    bool stateChanged(const char *state, uint32_t nowMs) {
        if (wantsBroker(state)) {
            const bool began = !inPlay_;
            inPlay_ = true;
            everPlayed_ = true;
            return began;
        }
        if (!inPlay_) return false;
        if (keepsBroker(state)) return false;  // still counts as play
        inPlay_ = false;
        endedMs_ = nowMs;
        return true;
    }
    bool inPlay() const { return inPlay_; }
    // Whether a session that exists is kept.
    bool kept(uint32_t nowMs) const {
        if (inPlay_) return true;
        return everPlayed_ && nowMs - endedMs_ < kGraceMs;
    }
    // Milliseconds until a session is no longer kept; 0 when it already is
    // not, or while a play mode is open (nothing to wait for).
    uint32_t graceLeftMs(uint32_t nowMs) const {
        if (inPlay_ || !everPlayed_) return 0;
        const uint32_t since = nowMs - endedMs_;
        return since < kGraceMs ? kGraceMs - since : 0;
    }

   private:
    bool inPlay_ = false;
    bool everPlayed_ = false;
    uint32_t endedMs_ = 0;
};

// What the service does with the client on one look.
enum class Step : uint8_t {
    Nothing,
    Start,  // in play, not running, nobody holds a pause: go through the start check
    Stop,   // running, no longer kept: end the session and the client's task
    Wait,   // running, no longer kept, but in the middle of an attempt: look again
};

// `midAttempt`: the client has no session and is inside a connection attempt
// (stopping it would wait for the attempt to end).
inline Step step(bool inPlay, bool kept, bool running, bool paused, bool startPending,
                 bool midAttempt) {
    if (inPlay) {
        if (running || paused || startPending) return Step::Nothing;
        return Step::Start;
    }
    if (kept || !running) return Step::Nothing;
    // A pause has already stopped the client or will; its resume looks again.
    if (paused) return Step::Nothing;
    return midAttempt ? Step::Wait : Step::Stop;
}

}  // namespace mqtt_play
