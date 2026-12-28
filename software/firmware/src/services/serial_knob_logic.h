// BENCH ONLY, never part of a release or a pull request.
#pragma once

#include <algorithm>
#include <cstdint>

namespace serial_knob {

// The speed knob turned over USB, as fast as a hand would. Whoever turns it has
// to keep talking: after a silence the knob goes back to zero, and once it is
// there the real knob counts again.
class Turn {
  public:
    static constexpr float percentPerMs = 0.2f;  // 60 % in 0.3 s
    static constexpr uint32_t nobodyThereMs = 2000;
    static constexpr long highest = 100;

    void to(float percent, uint32_t now) {
        from_ = percentAt(now);
        to_ = percent;
        since_ = heard_ = now;
        held_ = true;
    }

    // Only keeps a knob where it is: a word alone never turns it up again.
    void word(uint32_t now) {
        if (held_ && !left(now)) heard_ = now;
    }

    bool left(uint32_t now) const { return held_ && now - heard_ > nobodyThereMs; }

    float percentAt(uint32_t now) const {
        if (!held_) return 0;
        if (!left(now)) return turning(now);
        const uint32_t leftAt = heard_ + nobodyThereMs;
        return std::max(0.0f, turning(leftAt) - percentPerMs * (now - leftAt));
    }

    // False once the real knob counts.
    bool holds(uint32_t now) const { return held_ && !(left(now) && percentAt(now) <= 0); }

  private:
    float turning(uint32_t now) const {
        const float way = percentPerMs * (now - since_);
        return to_ > from_ ? std::min(to_, from_ + way) : std::max(to_, from_ - way);
    }

    float from_ = 0, to_ = 0;
    uint32_t since_ = 0, heard_ = 0;
    bool held_ = false;
};

}  // namespace serial_knob
