#ifndef OSSM_LOGIC_BELT_SCAN_LOGIC_H
#define OSSM_LOGIC_BELT_SCAN_LOGIC_H

// Tension Test Simple: slip detection from the board's motor current and the
// commanded position only (no HAT). Fed once per 0.1 mm step with the
// commanded position past homing's stop and the board current over idle in
// the firmware's units (percent of the 12-bit range).
//
// While the carriage is pressed into the stop, the belt and frame give a
// little, so the current climbs over about a millimetre of command
// (bench, 2026-12-13: 6.0 at -2.68 mm to full output at -1.8 mm). A belt
// that holds the servo's full output leaves the current flat at that level
// however far the command goes ("held"). A belt that skips a tooth drops its
// load at once: the current falls well below the peak it had reached while
// the command keeps going ("slip"). The peak before that is the force the
// belt held, the number to map to tension.
#include <cmath>

namespace belt_scan {

struct Tuning {
    // Firmware current over idle that counts as touching the stop (the
    // sensorless homing limit).
    float contactRise = 6.0f;
    // A slip is a fall below this share of the peak...
    float slipFraction = 0.6f;
    // ...once the peak has reached at least this much.
    float slipMinPeak = 8.0f;
    // Held: the peak grew by no more than this share over the last
    // `plateauMm` of command, with the peak at least `heldMinPeak`.
    float plateauGrowth = 0.03f;
    float plateauMm = 1.0f;
    float heldMinPeak = 15.0f;
};

enum class Outcome { Running, Slip, Held };

inline const char *outcomeName(Outcome outcome) {
    switch (outcome) {
        case Outcome::Slip: return "slip";
        case Outcome::Held: return "held";
        default: return "none";
    }
}

class Detector {
  public:
    explicit Detector(const Tuning &tuning = Tuning()) : tuning_(tuning) {}

    // One step. Returns Slip or Held once decided; Running until then.
    Outcome update(float cmdMm, float rise) {
        if (outcome_ != Outcome::Running) return outcome_;
        if (!touching_) {
            if (rise < tuning_.contactRise) return outcome_;
            touching_ = true;
            contactMm_ = cmdMm;
        }
        if (rise > peak_) {
            // Plateau window restarts only on real growth.
            if (peak_ <= 0 || rise > peak_ * (1.0f + tuning_.plateauGrowth)) grewAtMm_ = cmdMm;
            peak_ = rise;
            peakAtMm_ = cmdMm;
        }
        if (peak_ >= tuning_.slipMinPeak && rise < peak_ * tuning_.slipFraction) {
            outcome_ = Outcome::Slip;
            slipAtMm_ = cmdMm;
        } else if (peak_ >= tuning_.heldMinPeak && cmdMm - grewAtMm_ >= tuning_.plateauMm - 1e-4f) {
            outcome_ = Outcome::Held;
        }
        return outcome_;
    }

    Outcome outcome() const { return outcome_; }
    bool touching() const { return touching_; }
    float contactMm() const { return contactMm_; }
    float peak() const { return peak_; }
    float peakAtMm() const { return peakAtMm_; }
    float slipAtMm() const { return slipAtMm_; }

  private:
    Tuning tuning_;
    Outcome outcome_ = Outcome::Running;
    bool touching_ = false;
    float contactMm_ = 0;
    float peak_ = 0;
    float peakAtMm_ = 0;
    float grewAtMm_ = 0;
    float slipAtMm_ = 0;
};

// Validation only (never steers the test): the HAT's view of a skipped
// tooth between two steps. Either the carriage (motor side) jumped forward
// by more than `jumpMm` beyond what the command did, or the lag turned
// negative from a loaded press (at least `loadedLagMm`). The first slip on
// the bench (run 4, 2026-12-13) moved the HAT 0.75 mm in one 0.1 mm step
// (lag +0.47 to -0.18), not a whole 2 mm tooth. Free travel and held steps
// stay within 0.1 mm of the command. Pass NAN lags to use the jump alone.
inline bool hatSkipped(float prevCmdMm, float prevHatMm, float cmdMm, float hatMm,
                       float prevLagMm = NAN, float lagMm = NAN, float jumpMm = 0.5f,
                       float loadedLagMm = 0.3f) {
    if ((hatMm - prevHatMm) - (cmdMm - prevCmdMm) > jumpMm) return true;
    return std::isfinite(prevLagMm) && std::isfinite(lagMm) && prevLagMm >= loadedLagMm && lagMm < 0;
}

}  // namespace belt_scan

#endif  // OSSM_LOGIC_BELT_SCAN_LOGIC_H
