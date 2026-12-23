#pragma once
// BENCH ONLY, never part of a release or a pull request: a pretended wall.
//
// The carriage is free and follows its command. Only the program is told that
// it stands at a wall: its readings are cut off there, or its current is said
// to be past the ceiling. So the program waits, comes back and joins in again
// as at a real obstacle, and nothing is ever pushed against.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pretended_wall {

enum class Kind : uint8_t {
    None = 0,
    Motor = 1,    // as with a cap in the servo: the reading stops at the wall
    Current = 2,  // as without one: the current passes the ceiling there
};

struct Wall {
    Kind kind = Kind::None;
    float fromMm = 0;       // extension at which it stands
    uint32_t holdMs = 0;    // it is gone after this long, 0 = it stays
    float creepMmS = 0;     // it gives way at this speed
    uint32_t number = 0;    // every new setting gets the next one
};

class Pretender {
  public:
    // The carriage meets the wall only after it has been this far in front of
    // it, so a wall never appears behind a carriage on its way.
    static constexpr float rearmMm = 5.0f;
    // A carriage that comes free closes up with its command: the servo's own
    // lag of 17 ms, and no faster than the cap lets it go.
    static constexpr float closeSeconds = 0.017f, closeMmS = 60.0f;

    // One reading of where the carriage really is. Returns where it is said
    // to be.
    float sample(const Wall &wall, uint32_t nowMs, uint32_t sequence, float realMm) {
        if (wall.number != number_ || wall.kind == Kind::None) {
            rest();
            number_ = wall.number;
        }
        if (wall.kind == Kind::None) return believedMm_ = realMm_ = realMm;
        if (have_ && sequence == sequence_) return believedMm_;
        const float dt = have_ ? static_cast<float>(nowMs - atMs_) / 1000.0f : 0.0f;
        have_ = true;
        sequence_ = sequence;
        atMs_ = nowMs;
        realMm_ = realMm;
        if (realMm < wall.fromMm - rearmMm) armed_ = true;
        if (armed_ && !touching_ && realMm >= wall.fromMm) {
            armed_ = false;
            touching_ = true;
            closing_ = false;
            touchedAtMs_ = nowMs;
            ++touches_;
        }
        const uint32_t since = nowMs - touchedAtMs_;
        if (touching_ && wall.holdMs != 0 && since >= wall.holdMs) {
            touching_ = false;
            closing_ = true;
        }
        if (touching_ && realMm < wall.fromMm) touching_ = false;  // the command has come back
        if (touching_) {
            believedMm_ = std::min(realMm, wall.fromMm + wall.creepMmS * static_cast<float>(since) / 1000.0f);
        } else if (closing_ && realMm - believedMm_ > 0.1f) {
            const float gap = realMm - believedMm_;
            believedMm_ += std::min(gap * (1.0f - std::exp(-dt / closeSeconds)), closeMmS * dt);
        } else {
            closing_ = false;
            believedMm_ = realMm;
        }
        return believedMm_;
    }

    // No drawing plays: the next one starts afresh.
    void rest() { have_ = armed_ = touching_ = closing_ = false; }

    bool touching() const { return touching_; }
    uint32_t touches() const { return touches_; }
    float realMm() const { return realMm_; }
    float believedMm() const { return believedMm_; }

  private:
    bool have_ = false, armed_ = false, touching_ = false, closing_ = false;
    uint32_t number_ = 0, sequence_ = 0, atMs_ = 0, touchedAtMs_ = 0, touches_ = 0;
    float realMm_ = NAN, believedMm_ = NAN;
};

// What is done by itself after the carriage has met the wall, so that it always
// comes at the same moment of the drawing: the Force Limit goes off and, some
// time after that, Stop is pressed or Speed becomes 0.
enum class Act : uint8_t { None, LimitOff, Stop, Zero };
inline const char *name(Act act) {
    return act == Act::LimitOff ? "limit off" : act == Act::Stop ? "stop" : act == Act::Zero ? "zero" : "none";
}
struct Steps {
    uint32_t offMs = 0;     // after the touch; 0 = nothing happens
    Act then = Act::None;   // so long after the limit went off
    uint32_t thenMs = 0;
    uint32_t number = 0;    // every new setting gets the next one
};
class Sequence {
  public:
    // What has to be done now. Each set of steps runs once, from the next touch on.
    Act look(const Steps &steps, uint32_t nowMs, bool touching) {
        if (steps.number != number_) {
            number_ = steps.number;
            stage_ = steps.offMs ? Stage::Touch : Stage::Done;
            before_ = touching;
        }
        const bool touched = touching && !before_;
        before_ = touching;
        if (stage_ == Stage::Touch && touched) {
            stage_ = Stage::Off;
            sinceMs_ = nowMs;
        } else if (stage_ == Stage::Off && nowMs - sinceMs_ >= steps.offMs) {
            stage_ = steps.then == Act::None ? Stage::Done : Stage::Then;
            sinceMs_ = nowMs;
            return Act::LimitOff;
        } else if (stage_ == Stage::Then && nowMs - sinceMs_ >= steps.thenMs) {
            stage_ = Stage::Done;
            return steps.then;
        }
        return Act::None;
    }
    // No drawing plays: what has begun ends here.
    void rest() {
        before_ = false;
        if (stage_ != Stage::Touch) stage_ = Stage::Done;
    }

  private:
    enum class Stage : uint8_t { Done, Touch, Off, Then };
    Stage stage_ = Stage::Done;
    uint32_t number_ = 0, sinceMs_ = 0;
    bool before_ = false;
};

}  // namespace pretended_wall
