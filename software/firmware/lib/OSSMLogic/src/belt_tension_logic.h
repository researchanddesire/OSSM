#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>

// Belt tension test (OSSM HAT, drive on STEP/DIR, this board the bus master).
//
// The carriage is pressed against the machine's rear hard stop at rising
// force: a share of the servo's own output cap (drive register 0x18, RAM
// only, whole percents), 100 % being all the motor can push with. The servo's
// encoder sits on the motor, not on the carriage: while the belt holds, the
// motor stops where the carriage meets the stop (plus a little belt stretch).
// When the belt skips a tooth the motor turns on past that point while the
// carriage stays put, so the motor's position jumps by about one tooth
// (2 mm on a GT2 belt) and the stop seems to have moved by that much when it
// is touched again lightly.
//
// The firmware side (src/ossm/belt_tension) drives the motor and reads the
// encoder; everything that decides is here, with native tests in
// test/test_belt_tension.
namespace belt_tension {

struct Tuning {
    // Register cap (percent of the drive's output, not a force level) used
    // to find the stop and to touch it again after each level: low enough
    // that the belt can never slip, high enough to move a bare carriage
    // slowly (Force Limit floor measurements, docs/ossm-hat.md).
    int contactPercent = 18;
    // Force levels, in percent of the servo's own cap: the first of a fresh
    // run and the step between levels (Alex, 2026-12-13: 20 % in 2 % steps
    // to calibrate screw turns against tension; a belt that slips at 20 % is
    // reported as below 20 %).
    int startPercent = 50;  // Alex, 2026-12-14: 50 % in 5 % steps
    int stepPercent = 5;
    // Lowest register cap a level may write (setFixedCap refuses below 5 %).
    int minLevelCapPercent = 5;
    // Free gap the carriage backs off to before each push, in mm.
    float approachGapMm = 3.0f;
    // Back-off between levels and after each touch (Alex, 2026-12-14: 1 mm
    // instead of the 3 mm approach gap, to speed the test up). The cap is
    // still raised only once the motor follows the command again (free).
    float backOffMm = 1.0f;
    // How far past the stop each push is commanded, in mm. Short of one and
    // a half belt teeth, so one skipped tooth leaves the servo little error
    // to keep pressing with.
    float pushMm = 3.0f;
    // The carriage is at the stop once the motor lags the command this much.
    float contactLagMm = 0.8f;
    // How far past the stop the homing run measured the search may go.
    float searchMm = 25.0f;
    // The stop, touched again at the contact cap, moved this far: teeth
    // skipped. Half a 2 mm tooth.
    float slipShiftMm = 1.0f;
    // A push went this much deeper than the level before it: a tooth skipped
    // while pressing (belt stretch grows a few tenths per level at most).
    float slipJumpMm = 1.2f;
    // A push that gets this far past the stop is stopped at once.
    float runawayMm = 6.0f;
    // How long each level presses once the command has arrived, in ms. Well
    // short of the 3 s after which the 57AIM30 halves its output on a stall.
    uint32_t holdMs = 300;
};

// Register 0x18 value for a whole percent: tenths, units digit always 0 (no
// stall alarm).
inline uint16_t capRegister(int percent) {
    if (percent < 5) percent = 5;
    if (percent > 60) percent = 60;
    return static_cast<uint16_t>(percent * 10);
}

// The servo's own cap as a whole percent (its units digit is the stall
// alarm time, not output).
inline int ownPercent(uint16_t ownRegister) { return static_cast<int>(ownRegister / 10); }

// The register cap, in whole percent, for a force level (percent of the
// servo's own cap `own`, itself in whole percent). Never at or below the
// register floor. Low levels may sit below the contact cap: the carriage
// is backed off and free before the cap is raised to touch again.
inline int forceCapPercent(int force, int own, const Tuning &tuning = Tuning()) {
    if (force > 100) force = 100;
    int cap = static_cast<int>(std::lround(own * force / 100.0));
    if (cap > own) cap = own;
    return cap > tuning.minLevelCapPercent ? cap : tuning.minLevelCapPercent;
}

// The first force level of a run. `resumePercent` is the level that slipped
// last time (0 for none): the run picks up there instead of starting over.
inline int firstLevel(int resumePercent, const Tuning &tuning = Tuning()) {
    int level = resumePercent > 0 ? resumePercent : tuning.startPercent;
    if (level > 100) level = 100;
    if (level < 1) level = 1;
    return level;
}

// The level after `level`, or 0 when `level` was 100 % (the servo's own cap).
inline int nextLevel(int level, const Tuning &tuning = Tuning()) {
    if (level >= 100) return 0;
    const int next = level + (tuning.stepPercent > 0 ? tuning.stepPercent : 1);
    return next > 100 ? 100 : next;
}

enum class Slip : uint8_t { None, Jump, Shift, Runaway };

inline const char *slipName(Slip slip) {
    switch (slip) {
        case Slip::Jump: return "jump";
        case Slip::Shift: return "shift";
        case Slip::Runaway: return "runaway";
        default: return "none";
    }
}

// One level's verdict. `depthMm`: how far past the stop (as touched at the
// contact cap) the motor got while pressing at this level. `previousDepthMm`:
// the same for the level before (NAN for the first of a run).
// `contactShiftMm`: how far the stop seems to have moved when touched again
// at the contact cap after this level (NAN when it was not measured).
inline Slip judge(float depthMm, float previousDepthMm, float contactShiftMm,
                  const Tuning &tuning = Tuning()) {
    if (std::isfinite(depthMm) && depthMm >= tuning.runawayMm) return Slip::Runaway;
    if (std::isfinite(contactShiftMm) && std::fabs(contactShiftMm) >= tuning.slipShiftMm)
        return Slip::Shift;
    if (std::isfinite(depthMm) && std::isfinite(previousDepthMm) &&
        depthMm - previousDepthMm >= tuning.slipJumpMm)
        return Slip::Jump;
    // The first level of a run has nothing to compare with; the stop touched
    // again afterwards (Shift) decides it.
    return Slip::None;
}

// The tension figure: the highest force level the belt held. 0 when it held
// none of this run's levels (shown as "below" the first one).
inline int heldBelow(int slipPercent, int firstPercent, const Tuning &tuning = Tuning()) {
    if (slipPercent <= firstPercent) return 0;
    const int held = slipPercent - (tuning.stepPercent > 0 ? tuning.stepPercent : 1);
    return held > 0 ? held : 0;
}

// Screw advice (Alex, 2026-12-14): a quarter turn per 10 % short of 100 %,
// to the nearest quarter, at most three quarters. 0: nothing to tighten.
inline int tightenQuarters(int tensionPercent) {
    const int deficit = 100 - tensionPercent;
    if (deficit <= 0) return 0;
    const int quarters = static_cast<int>(std::lround(deficit / 10.0));
    return quarters < 1 ? 1 : quarters > 3 ? 3 : quarters;
}

inline float roundToEighth(float turns) { return std::round(turns * 8.0f) / 8.0f; }

// How far to turn the tension screw. The relationship is not linear and
// differs from machine to machine, so it is learned as it goes: the slope
// between the last two attempts whose screw positions differ (tension points
// per turn), else the slope this machine showed before (stored by the
// caller), else a quarter turn as a careful first step.
class TurnAdvisor {
  public:
    static constexpr int maxPoints = 16;
    static constexpr float defaultTurns = 0.25f;
    static constexpr float minTurns = 0.125f;
    static constexpr float maxTurns = 1.0f;

    void reset() { count_ = 0; turns_ = 0; }

    // A finished attempt: `turnsBefore` is what the user says they turned
    // the screw since the attempt before (tightening positive).
    void record(float turnsBefore, int tension) {
        if (std::isfinite(turnsBefore)) turns_ += turnsBefore;
        if (count_ == maxPoints) {
            for (int i = 1; i < maxPoints; ++i) points_[i - 1] = points_[i];
            --count_;
        }
        points_[count_++] = {turns_, tension};
    }

    int count() const { return count_; }
    float totalTurns() const { return turns_; }

    // Tension points per turn from this session, NAN when it cannot tell.
    float sessionSlope() const {
        if (count_ < 2) return NAN;
        const Point &last = points_[count_ - 1];
        for (int i = count_ - 2; i >= 0; --i) {
            const float dTurns = last.turns - points_[i].turns;
            if (std::fabs(dTurns) < 0.06f) continue;
            const float slope = (last.tension - points_[i].tension) / dTurns;
            // Tightening must raise the tension. Anything else is noise or a
            // screw turned the other way; do not steer by it.
            return slope > 0.5f ? slope : NAN;
        }
        return NAN;
    }

    // Turns to reach `target` from `tension`, rounded to an eighth and kept
    // within [minTurns, maxTurns]. `storedSlope`: what this machine showed
    // before (NAN for none). 0 when the target is met.
    float recommend(int tension, int target, float storedSlope) const {
        if (tension >= target) return 0.0f;
        float slope = sessionSlope();
        if (!std::isfinite(slope)) slope = storedSlope;
        if (!std::isfinite(slope) || slope <= 0.5f) return defaultTurns;
        float turns = static_cast<float>(target - tension) / slope;
        if (turns < minTurns) turns = minTurns;
        if (turns > maxTurns) turns = maxTurns;
        return roundToEighth(turns);
    }

  private:
    struct Point {
        float turns;
        int tension;
    };
    Point points_[maxPoints] = {};
    int count_ = 0;
    float turns_ = 0;
};

// Blend a new slope into the stored one, so one odd attempt does not
// overwrite what earlier sessions learned.
inline float blendSlope(float stored, float fresh) {
    if (!std::isfinite(fresh) || fresh <= 0.5f) return stored;
    if (!std::isfinite(stored) || stored <= 0.5f) return fresh;
    return stored * 0.5f + fresh * 0.5f;
}

// Turns entered on the wired remote's knob, in eighths: "+3/8", "-1 1/4".
inline void formatTurns(int eighths, char *out, int size) {
    const char sign = eighths < 0 ? '-' : '+';
    const int magnitude = eighths < 0 ? -eighths : eighths;
    const int whole = magnitude / 8;
    int num = magnitude % 8;
    int den = 8;
    while (num != 0 && num % 2 == 0) {
        num /= 2;
        den /= 2;
    }
    if (num == 0) snprintf(out, size, "%c%d", sign, whole);
    else if (whole == 0) snprintf(out, size, "%c%d/%d", sign, num, den);
    else snprintf(out, size, "%c%d %d/%d", sign, whole, num, den);
}

}  // namespace belt_tension
