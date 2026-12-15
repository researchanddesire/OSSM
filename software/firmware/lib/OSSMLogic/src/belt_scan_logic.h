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

// Everything but `contactRise` is relative to what this machine's own
// current does, so a different board gain or motor changes the levels but
// not the decision (Alex, 2026-12-14). `contactRise` is the one absolute
// gate: a press only counts as the stop once it reaches the homing limit.
struct Tuning {
    // Firmware current over idle that counts as touching the stop (the
    // sensorless homing limit, Config::Driver::sensorlessCurrentLimit).
    float contactRise = 6.0f;
    // A slip is a fall below this share of the peak reached since contact.
    float slipFraction = 0.6f;
    // Held (the belt holds whatever the motor gives, tension 100 %): the
    // current has stopped rising and holds steady. The peak grew by no more
    // than `plateauGrowth` over the last `plateauMm` of command, and every
    // reading in that stretch stayed within `steadyFraction` of the peak.
    float plateauGrowth = 0.03f;
    float plateauMm = 1.0f;
    float steadyFraction = 0.8f;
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
            if (peak_ <= 0 || rise > peak_ * (1.0f + tuning_.plateauGrowth)) {
                grewAtMm_ = cmdMm;
                windowMin_ = rise;
            }
            peak_ = rise;
            peakAtMm_ = cmdMm;
        }
        windowMin_ = std::fmin(windowMin_, rise);
        if (rise < peak_ * tuning_.slipFraction) {
            outcome_ = Outcome::Slip;
            slipAtMm_ = cmdMm;
        } else if (cmdMm - grewAtMm_ >= tuning_.plateauMm - 1e-4f &&
                   windowMin_ >= peak_ * tuning_.steadyFraction) {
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
    float windowMin_ = 0;  // lowest reading since the peak last grew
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


// ---------------------------------------------------------------- tension

// Rough amps from the board's current over idle (firmware units), fitted
// against HAT supply current on one bench board (2026-12-13):
// rise ~ 5.12 x A + 5.53. Approximate; not a calibration.
inline float estimatedAmps(float rise) { return (rise - 5.53f) / 5.12f; }

// Board current over idle when the belt holds the servo's full output: the
// plateau of four held runs on the bench (2026-12-13: 35.2 to 35.7).
constexpr float defaultFullRise = 35.4f;

// Tension as a share of what holds the servo's full output, from the peak
// board current before a slip. The board reads supply current, which grows
// with the square of the motor's force at a stall (HAT stall test,
// 2026-12-11: caps 20/30/40 % drew 0.49/1.32/2.47 A), so force, and the
// belt's grip, goes with its square root. Rests on ONE slip so far (run 4,
// 5.7 A against a 5.8 A plateau, which reads 98 %): a shape, not a
// calibration. Returns 0..99 for a slip (100 is kept for a belt that held).
inline int tensionPercent(float slipPeakRise, float fullRise = defaultFullRise) {
    const float full = estimatedAmps(fullRise);
    const float slip = estimatedAmps(slipPeakRise);
    if (!(full > 0)) return 0;
    if (!(slip > 0)) return 0;
    const int percent = static_cast<int>(std::lround(100.0 * std::sqrt(slip / full)));
    return percent < 0 ? 0 : (percent > 99 ? 99 : percent);
}

// ---------------------------------------------------------------- homing

// A belt that skips during a homing pass never lets the current reach the
// homing limit: the stop holds the carriage, the motor turns on and the belt
// jumps teeth until the pass runs out of travel. Fed with each homing
// reading (any units, the same as `limit`) and the commanded position in mm,
// this calls that a slip when the reading, after climbing to at least
// `armFraction` of the limit:
//   - fell below `dropFraction` of its peak and climbed back twice (teeth
//     going one after another), or
//   - stayed at or above `armFraction` of the limit for `sustainMm` of
//     command without reaching the limit (readings that average over a
//     skipping belt).
// `contactMm` is where the reading first climbed (logged; homing homes on
// the furthest the command went once stopped, homing.cpp).
// Thresholds are not measured on a slipping homing run yet.
struct HomingSlipTuning {
    float armFraction = 0.6f;
    float dropFraction = 0.6f;
    int drops = 2;
    float sustainMm = 4.0f;
    // Rises further apart than this start a new count.
    float windowMm = 10.0f;
};

class HomingSlipWatch {
  public:
    explicit HomingSlipWatch(float limit, const HomingSlipTuning &tuning = HomingSlipTuning())
        : limit_(limit), tuning_(tuning) {}

    // True once a slip is decided (stays true).
    bool update(float mm, float reading) {
        if (slipped_ || !(limit_ > 0)) return slipped_;
        const float arm = limit_ * tuning_.armFraction;
        if (!armed_) {
            if (reading >= arm) {
                armed_ = true;
                if (!counting_ || std::fabs(mm - contactMm_) > tuning_.windowMm) {
                    counting_ = true;
                    contactMm_ = mm;
                    drops_ = 0;
                }
                armedAtMm_ = mm;
                peak_ = reading;
            }
            return false;
        }
        if (reading > peak_) peak_ = reading;
        if (reading < peak_ * tuning_.dropFraction) {
            armed_ = false;
            if (++drops_ >= tuning_.drops) {
                slipped_ = true;
                why_ = "drops";
            }
        } else if (reading >= arm && std::fabs(mm - armedAtMm_) >= tuning_.sustainMm) {
            slipped_ = true;
            why_ = "sustained";
        } else if (reading < arm) {
            // Below the arming level but not a drop: wait for it to climb.
        }
        return slipped_;
    }

    bool slipped() const { return slipped_; }
    float contactMm() const { return contactMm_; }
    float peak() const { return peak_; }
    const char *why() const { return why_; }

  private:
    float limit_;
    HomingSlipTuning tuning_;
    bool armed_ = false;
    bool counting_ = false;
    bool slipped_ = false;
    int drops_ = 0;
    float contactMm_ = 0;
    float armedAtMm_ = 0;
    float peak_ = 0;
    const char *why_ = "";
};

// Homing's second, slow touch of the stop: how far it sits past the first,
// fast one, along the pass. Bench (2026-12-13, 6 passes on 1ccf59c): an
// intact belt read -0.1 to -0.3 mm (the slow touch lands a little short),
// a skipped tooth +1.3 and +1.5 mm (a 2 mm tooth less the overrun
// difference). One pass read +0.25, too little for a tooth. The threshold
// sits near the middle, under half a tooth: 0.8 mm.
constexpr float retouchSkipMm = 0.8f;
inline bool retouchShowsSkip(float shiftMm, float threshold = retouchSkipMm) { return shiftMm > threshold; }

}  // namespace belt_scan

#endif  // OSSM_LOGIC_BELT_SCAN_LOGIC_H
