#pragma once

#include <cstdint>

// The button library holds every press back for 400 ms, in case a second one
// makes it a double click. On most pages a double click means nothing, so
// there a press is answered as soon as the button is let go, and the second
// press of a quick pair is left out here instead: the first one has already
// changed the page, and a second one that got through would press a button on
// the new page nobody has seen yet. Pure logic; the Lockbox answers its
// presses the same way (its utils/pressPair.h).
class PressPair {
  public:
    // A press that begins this soon after the last one was let go belongs to
    // it (the button library's own click time).
    static constexpr uint32_t pairMs = 400;

    // The button went down.
    void down(uint32_t nowMs) {
        second_ = released_ && static_cast<uint32_t>(nowMs - releasedMs_) < pairMs;
    }

    // The press in progress is the second of a quick pair.
    bool second() const { return second_; }

    // The button was let go after a short press. True when the press counts.
    // The press after a pair counts again. `heldBack`: the library has waited
    // for a second press already, so the next one starts afresh.
    bool counts(uint32_t nowMs, bool heldBack) {
        const bool second = second_;
        second_ = false;
        released_ = !second && !heldBack;
        releasedMs_ = nowMs;
        return !second;
    }

  private:
    uint32_t releasedMs_ = 0;
    bool released_ = false;
    bool second_ = false;
};
