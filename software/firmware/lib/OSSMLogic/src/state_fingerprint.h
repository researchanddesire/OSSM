#pragma once

#include <cstddef>

// Whether a Bluetooth client has to be told about the machine's state again:
// pure logic, no hardware.
//
// This is asked every 20 ms while a client is connected. The answer used to
// come from writing every field into one text and comparing that with the last
// one; comparing the fields themselves takes a fraction of the time and no
// heap. What counts as a change is the same: whole percents, the state's name,
// and the texts a client shows.
namespace state_fingerprint {

constexpr size_t numberCount = 8;

template <class Text>
struct Fields {
    // One literal per state (Boost.SML's own), so the address identifies it.
    const char *state;
    // Speed, stroke, sensation, depth, pattern, force, HAT, paired.
    int numbers[numberCount];
    const Text &error;
    const Text &pairingCode;
    const Text &targetVersion;
    const Text &sessionId;
};

template <class Text>
class Watch {
  public:
    // Nothing was sent yet, or a new client has to get the state from scratch.
    bool known() const { return known_; }
    void forget() { known_ = false; }

    // True when `now` differs from the last call's, or nothing is known.
    bool changed(const Fields<Text> &now) {
        bool different = !known_ || state_ != now.state;
        state_ = now.state;
        for (size_t i = 0; i < numberCount; ++i) {
            different |= numbers_[i] != now.numbers[i];
            numbers_[i] = now.numbers[i];
        }
        different |= keep(error_, now.error);
        different |= keep(pairingCode_, now.pairingCode);
        different |= keep(targetVersion_, now.targetVersion);
        different |= keep(sessionId_, now.sessionId);
        known_ = true;
        return different;
    }

  private:
    // Copies only a text that changed: an unchanged one stays off the heap.
    static bool keep(Text &kept, const Text &now) {
        if (kept == now) return false;
        kept = now;
        return true;
    }

    bool known_ = false;
    const char *state_ = nullptr;
    int numbers_[numberCount] = {};
    Text error_, pairingCode_, targetVersion_, sessionId_;
};

}  // namespace state_fingerprint
