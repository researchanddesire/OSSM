#pragma once

#include <algorithm>
#include <cstdint>
#include "drawn_waveform.h"

namespace drawn_pattern {

// A drawing under a speed ceiling (a hot motor, a weak supply: drive_guard)
// plays as if somebody had turned Speed down: the same shape, only slower.
//
// Every new pace makes the player plan its ready rows again, and the voltage
// of a supply never stands still. So a lower ceiling counts at once, and a
// higher one only when it is 3 % above the one in force.
class PaceCeiling {
public:
    static constexpr double riseShare = 1.03;

    // The Speed (0 to 1) to play at when `asked` is set. `ceiling` is in the
    // units of `fullSpeed`, 0 for none.
    double limit(double asked, double ceiling, const Waveform &curve, double span, double fullSpeed,
                 double acceleration, uint32_t frameMs) {
        const double before = value_;
        if (!(ceiling > 0)) value_ = 0;
        else if (!(value_ > 0) || ceiling < value_ || ceiling >= riseShare * value_) value_ = ceiling;
        if (!(value_ > 0)) return asked;
        const double slope = curve.maximumSlope(span);
        if (value_ != before || slope != slope_ || acceleration != acceleration_) {
            slope_ = slope;
            acceleration_ = acceleration;
            const double fastest = slope * curve.pace(span, fullSpeed, acceleration, 1, frameMs).rate;
            share_ = fastest > value_ ? value_ / fastest : 1;
        }
        return std::min(asked, share_);
    }
    // The ceiling in force, 0 for none.
    double value() const { return value_; }

private:
    double value_ = 0, share_ = 1, slope_ = 0, acceleration_ = 0;
};

} // namespace drawn_pattern
