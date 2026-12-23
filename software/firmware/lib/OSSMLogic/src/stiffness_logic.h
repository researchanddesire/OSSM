#pragma once

// Stiffness: how much the rod gives when it meets a body, separate from the
// Force Limit (which caps the peak push). A setting of 0-100 is mapped to the
// 57AIM30's three loop settings, written to the drive's RAM through the drive
// tuning layer (src/services/driveTuning.h, rules in drive_tuning_logic.h):
//
//   0x07 position loop KP: lower = the target pulls less per mm of offset,
//        so the rod yields like a spring;
//   0x05 speed loop P: lower = the motor fights a push less hard;
//   0x06 speed loop integral time: longer = a steady offset builds up force
//        more slowly (2000 ms is the softest the drive takes).
//
// 100 is the drive's own values (the stock, firm feel). Lower settings scale
// the two gains down and stretch the integral time. Nothing is ever set
// stiffer than the drive's own values: the stock gains are already the
// firmest that is known to be stable on the Test Rig.
//
// Header-only, so the mapping, clamping, write order and the rest detector
// run in the native tests (test/test_stiffness).

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "drive_tuning_logic.h"
#include "live_tune_logic.h"

namespace stiffness {

constexpr int minimumPercent = 0;
constexpr int maximumPercent = 100;
// The drive's own values: nothing is written.
constexpr int defaultPercent = 100;

// The setting after a restart: the stored one, or the drive's own gains when
// nothing usable is stored (`stored` < 0) or this image doesn't offer the
// setting. Another image may have stored one, and here nobody could change it.
inline int startPercent(int stored, bool offered) {
    return offered && stored >= minimumPercent && stored <= maximumPercent ? stored : defaultPercent;
}

inline int clampPercent(float value) {
    if (!std::isfinite(value)) return defaultPercent;
    const long rounded = std::lround(value);
    if (rounded < minimumPercent) return minimumPercent;
    if (rounded > maximumPercent) return maximumPercent;
    return static_cast<int>(rounded);
}

// One row of the stiffness table. Shares are of the drive's own value;
// `integralMs` is the integral time to use at least (0 = the drive's own).
//
// NOT MEASURED YET. These rows are a starting point picked from the manual's
// ranges, to be replaced with the Drive Tuning Lab's gain sweeps and push
// tests (docs/drive-tuning-lab.md, tests 2 to 5) and the Stiffness bench
// checklist (docs/stiffness.md). Keep the rows sorted by percent, with 0 and
// 100 present, and 100 at the drive's own values.
struct Point {
    int percent;
    float positionShare;  // 0x07
    float speedShare;     // 0x05
    uint16_t integralMs;  // 0x06, at least this; 0 = the drive's own
};
//
// Softest row widened 2026-12-12 at Alex's request after a hands-on test on
// the bench OSSM (own 0x07=3000, 0x05=3000, 0x06=10): 35 % / 50 % at 0 was
// not soft enough to feel. 0 now goes to 8 % / 15 % of the own gains
// (0x07 3000 -> 240, 0x05 3000 -> 450), still inside the layer's ranges
// (0x07 >= 60, 0x05 >= 100).
constexpr Point table[] = {
    {0, 0.08f, 0.15f, 2000},
    {25, 0.25f, 0.35f, 1000},
    {50, 0.50f, 0.60f, 400},
    {75, 0.75f, 0.82f, 150},
    {100, 1.00f, 1.00f, 0},
};
constexpr size_t tableSize = sizeof(table) / sizeof(table[0]);

// Never below this share of the drive's own gains, whatever the table says.
// At 8 % of the own position gain a free carriage trails its command by
// about 12 times the stock lag (0.2 s of travel): play at speed loses most
// of its stroke, and a Stop lets the carriage catch up with the stopped
// command at the firm gains once they are back. Both are on the bench
// checklist; the layer's own ranges (0x07 >= 60, 0x05 >= 100) still apply.
constexpr float minimumPositionShare = 0.08f;
constexpr float minimumSpeedShare = 0.15f;

// The free carriage trails its command by this much travel at the drive's
// own gains (drive_cap_logic.h, PressTuning: 1 mm at 65 mm/s, 2 mm at 115,
// 3.5 mm at 200, measured 2026-12).
constexpr float stockLagSeconds = 0.017f;

struct Shares {
    float position = 1;
    float speed = 1;
    float integralMs = 0;  // 0 = the drive's own
};

// The table's row for `percent`, interpolated linearly between rows (the
// integral time geometrically, since it spans 2 to 2000 ms). `ownIntegral`
// is the drive's own 0x06: a row never shortens it.
inline Shares sharesFor(int percent, uint16_t ownIntegral) {
    const int p = clampPercent(static_cast<float>(percent));
    size_t upper = 1;
    while (upper < tableSize - 1 && table[upper].percent < p) ++upper;
    const Point &a = table[upper - 1];
    const Point &b = table[upper];
    const float span = static_cast<float>(b.percent - a.percent);
    float t = span > 0 ? (p - a.percent) / span : 0.0f;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    Shares out;
    out.position = a.positionShare + (b.positionShare - a.positionShare) * t;
    out.speed = a.speedShare + (b.speedShare - a.speedShare) * t;
    if (out.position < minimumPositionShare) out.position = minimumPositionShare;
    if (out.speed < minimumSpeedShare) out.speed = minimumSpeedShare;
    if (out.position > 1) out.position = 1;
    if (out.speed > 1) out.speed = 1;
    const float own = ownIntegral > 0 ? ownIntegral : 1.0f;
    const float ia = a.integralMs > own ? a.integralMs : own;
    const float ib = b.integralMs > own ? b.integralMs : own;
    const float integral = std::exp(std::log(ia) + (std::log(ib) - std::log(ia)) * t);
    out.integralMs = integral > own + 0.5f ? integral : 0;
    return out;
}

// The three register values, as the drive tuning layer will write them.
struct Gains {
    uint16_t position = 0;  // 0x07
    uint16_t speed = 0;     // 0x05
    uint16_t integral = 0;  // 0x06

    bool operator==(const Gains &other) const {
        return position == other.position && speed == other.speed && integral == other.integral;
    }
    bool operator!=(const Gains &other) const { return !(*this == other); }
    bool known() const { return position != 0 && speed != 0 && integral != 0; }
};

// The drive's own values make sense to scale from (drive_tuning::originalUsable).
inline bool usable(const Gains &own) {
    return drive_tuning::originalUsable(drive_tuning::positionGainRegister, own.position) &&
           drive_tuning::originalUsable(drive_tuning::speedGainRegister, own.speed) &&
           drive_tuning::originalUsable(drive_tuning::speedIntegralRegister, own.integral);
}

// What to write for `percent`, given the drive's own values: clamped to the
// layer's ranges, 0x05 and 0x07 keeping the parity of their units digit.
// 100 (and anything the shares round back to) is exactly the drive's own.
// All zero when the drive's own values are not usable.
inline Gains gainsFor(int percent, const Gains &own) {
    if (!usable(own)) return Gains{};
    const Shares s = sharesFor(percent, own.integral);
    Gains out;
    auto scaled = [](uint16_t value, float share) {
        return static_cast<int32_t>(std::lround(value * share));
    };
    out.position = s.position >= 1 ? own.position
        : drive_tuning::shapeForPlay(drive_tuning::positionGainRegister,
                                     scaled(own.position, s.position), own.position);
    out.speed = s.speed >= 1 ? own.speed
        : drive_tuning::shapeForPlay(drive_tuning::speedGainRegister, scaled(own.speed, s.speed), own.speed);
    out.integral = s.integralMs <= 0 ? own.integral
        : drive_tuning::shapeForPlay(drive_tuning::speedIntegralRegister,
                                     static_cast<int32_t>(std::lround(s.integralMs)), own.integral);
    // Never firmer than the drive's own (shape may round a gain up by one
    // to keep its parity).
    if (out.position > own.position) out.position = own.position;
    if (out.speed > own.speed) out.speed = own.speed;
    if (out.integral < own.integral) out.integral = own.integral;
    return out;
}

// How much further a free carriage trails its command than at the drive's
// own position gain: the position loop's lag goes as 1 / KP. At least 1.
// A gain the drive holds as a share of its own, for the force reading
// (force_estimate_logic.h: push per millimetre of following error). 1 when
// either is unknown; never above 1 (nothing is set firmer than own).
inline float gainShare(uint16_t applied, uint16_t own) {
    if (applied == 0 || own == 0 || applied >= own) return 1.0f;
    return static_cast<float>(applied) / own;
}

inline float lagScale(const Gains &applied, const Gains &own) {
    if (applied.position == 0 || own.position == 0 || applied.position >= own.position) return 1.0f;
    return static_cast<float>(own.position) / applied.position;
}

// The free carriage's expected lag at `speedMmS` with that scale, in mm.
inline float expectedLagMm(float speedMmS, float scale) {
    return stockLagSeconds * scale * std::fabs(speedMmS);
}

// The order to write the three registers in going from `from` to `to`, so
// that every step in between is a mix of the two that keeps the speed loop
// at least as stiff, relative to the position loop, as at either end
// (a cascade needs the inner loop faster than the outer one):
//   softer: position gain first, then the speed gain, then the integral;
//   firmer: integral first, then the speed gain, then the position gain.
// Registers whose value does not change are left out. Returns the count.
inline size_t writeOrder(const Gains &from, const Gains &to, uint16_t out[3]) {
    const bool softer = to.position < from.position ||
                        (to.position == from.position && to.speed < from.speed) ||
                        (to.position == from.position && to.speed == from.speed &&
                         to.integral > from.integral);
    const uint16_t soft[3] = {drive_tuning::positionGainRegister, drive_tuning::speedGainRegister,
                              drive_tuning::speedIntegralRegister};
    const uint16_t firm[3] = {drive_tuning::speedIntegralRegister, drive_tuning::speedGainRegister,
                              drive_tuning::positionGainRegister};
    const uint16_t *order = softer ? soft : firm;
    size_t count = 0;
    for (size_t i = 0; i < 3; ++i) {
        const uint16_t reg = order[i];
        const uint16_t a = reg == drive_tuning::positionGainRegister ? from.position
                         : reg == drive_tuning::speedGainRegister ? from.speed : from.integral;
        const uint16_t b = reg == drive_tuning::positionGainRegister ? to.position
                         : reg == drive_tuning::speedGainRegister ? to.speed : to.integral;
        if (a != b) out[count++] = reg;
    }
    return count;
}

inline uint16_t valueOf(const Gains &gains, uint16_t reg) {
    switch (reg) {
        case drive_tuning::positionGainRegister: return gains.position;
        case drive_tuning::speedGainRegister: return gains.speed;
        case drive_tuning::speedIntegralRegister: return gains.integral;
        default: return 0;
    }
}

// The registers a Stiffness session records and may change, as a
// driveTuning::beginSession mask: 0x05, 0x06, 0x07 and never 0x18 (the Force
// Limit owns the cap) or 0x03.
inline uint8_t sessionMask() {
    uint8_t mask = 0;
    const uint16_t regs[3] = {drive_tuning::positionGainRegister, drive_tuning::speedGainRegister,
                              drive_tuning::speedIntegralRegister};
    for (uint16_t reg : regs) mask = static_cast<uint8_t>(mask | (1u << drive_tuning::indexOf(reg)));
    return mask;
}

// Whether the commanded carriage has stood still for `restMs`. Changes are
// written only then unless live writes are known to be safe: a change of
// all three registers takes several hundred milliseconds of bus time (one
// write and one read-back each), far longer than a stroke's turn-round.
class RestDetector {
  public:
    // Unmeasured: a turn-round of a slow stroke stands still for under
    // 100 ms; a stopped pattern (speed 0) or the gap before play starts is
    // longer.
    static constexpr uint32_t restMs = 250;
    // Steps of jitter that still count as standing (the counter is read in
    // one frame; a stopped stepper does not move at all).
    static constexpr int32_t toleranceSteps = 2;

    void reset() { have_ = false; }

    void sample(int32_t position, uint32_t nowMs) {
        if (!have_ || std::abs(position - anchor_) > toleranceSteps) {
            have_ = true;
            anchor_ = position;
            since_ = nowMs;
        }
        now_ = nowMs;
    }

    bool atRest() const { return have_ && static_cast<uint32_t>(now_ - since_) >= restMs; }

  private:
    bool have_ = false;
    int32_t anchor_ = 0;
    uint32_t since_ = 0;
    uint32_t now_ = 0;
};

// Whether gain writes while the carriage moves are safe. Not anywhere: the
// Drive Tuning Lab's Live tune (test 9, 2026-12-12) jumped 3 to 4 mm on
// writes mid-stroke at 120 and 200 mm/s.
constexpr bool liveWritesKnownSafe = false;

// Writes at a turn-round, one live_tune step at a time: 210 writes at 40,
// 120 and 200 mm/s with the carriage stopped at the turn jumped 0.18 mm at
// most (test 9, 2026-12-12). In play a pattern does not wait at the turn,
// so a write lands as the carriage sets off again; each one's jump is
// measured (live_tune::JumpMeter on the Force Limit's lag) and one over
// turnTripMm turns turn-round writes off until play ends.
constexpr bool turnWritesKnownSafe = true;
constexpr float turnStepRatio = 1.25f;
constexpr float turnTripMm = 2.0f;

// A turn-round: the stepper has finished its move (a pattern that stops
// between strokes) or its counter has just reversed (one that does not).
// Sampled every few ms while a change waits; each turn-round is taken once.
class TurnDetector {
  public:
    void reset() {
        have_ = false;
        direction_ = 0;
        pending_ = false;
    }
    void sample(int32_t position, bool running) {
        if (!running) {
            // Standing still: one turn-round per stop.
            if (wasRunning_) pending_ = true;
            wasRunning_ = false;
            // The next move's direction starts afresh: not a second turn.
            direction_ = 0;
            have_ = true;
            last_ = position;
            return;
        }
        wasRunning_ = true;
        if (have_ && position != last_) {
            const int dir = position > last_ ? 1 : -1;
            if (direction_ != 0 && dir != direction_) pending_ = true;
            direction_ = dir;
        }
        have_ = true;
        last_ = position;
    }
    // A turn-round since the last take.
    bool take() {
        const bool turn = pending_;
        pending_ = false;
        return turn;
    }

  private:
    bool have_ = false;
    bool wasRunning_ = true;
    bool pending_ = false;
    int direction_ = 0;
    int32_t last_ = 0;
};

// The one write a turn-round gets on the way from `applied` to `want`: the
// first register in write order that differs, one live_tune step. False
// when nothing differs.
inline bool turnStep(const Gains &applied, const Gains &want, const Gains &own, uint16_t &reg, uint16_t &value) {
    uint16_t order[3];
    const size_t count = writeOrder(applied, want, order);
    for (size_t i = 0; i < count; ++i) {
        const uint16_t held = valueOf(applied, order[i]);
        const uint16_t next = live_tune::stepToward(order[i], held, valueOf(want, order[i]), valueOf(own, order[i]),
                                                    turnStepRatio);
        if (next != held) {
            reg = order[i];
            value = next;
            return true;
        }
    }
    return false;
}

// Whether a change may be written now. `liveWritesSafe` comes from the bench
// (see the checklist): until then a change waits for the carriage to rest.
inline bool mayWrite(bool liveWritesSafe, bool atRest) { return liveWritesSafe || atRest; }

}  // namespace stiffness
