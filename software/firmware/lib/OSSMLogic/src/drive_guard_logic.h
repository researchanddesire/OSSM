#pragma once

// Thermal and supply guard, and the servo's alarm messages (57AIM30 on an
// OSSM HAT). Pure logic, no hardware; the firmware side is
// src/services/driveGuard.cpp and the procedure docs/drive-guard.md.
//
// Three readings the HAT already polls with every telemetry read:
//
//   0x12, drive temperature in whole degrees C (manual: 0-100). The motor
//   itself is rated to 85 C. On the Test Rig a servo left pressing on a stop
//   went from 35 to 66 C in nine minutes (docs/ossm-hat.md). Past
//   `derateFromC` the guard lowers the top speed and the Force Limit's
//   output cap step by step; at `stopC` play stops and the cool-down page
//   waits for `resumeC`.
//
//   0x11, supply voltage. A 19 V supply cannot drive the carriage to the
//   firmware's 1000 mm/s: Simple Penetration at 100 % reached 838 mm/s on
//   19.2 V (Test Rig Thailand, 2026-12-10), and a pattern that asks for more
//   runs tens of millimetres behind its command. The guard caps the top
//   speed of every move at what the settled supply can reach. The same
//   supply is pumped at every turn-round (19 V to 25 V measured) as the
//   motor brakes into it. The guard records those peaks. Near the
//   over-voltage alarm (0x15) it can also soften acceleration, which is also
//   the deceleration. That part is off: nobody has measured that it helps.
//
//   0x0E, alarm code. Decoded into a message and a recovery step.
//
// What it never does: write the drive. The cap goes through the Force
// Limit (an effective setting no higher than the guard's), which keeps its
// own rules (never raise while held, RAM only, units digit 0). The speed
// ceiling is applied to the moves the firmware sends, not to the speed the
// user set: settings.speed, the knob and the BLE speed are untouched, and a
// ceiling that lifts rises slowly (`riseMmSPerS`), so the carriage never
// jumps to a speed the user did not see coming.
//
// NOT MEASURED YET: every threshold below is a starting point named so the
// bench can replace it (docs/drive-guard.md). The over-voltage alarm level
// is not in the manual. It gives 24-36 V as the supply range, so the alarm
// comes somewhere above 36 V.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "drive_cap_logic.h"
#include "motor_supply.h"

namespace drive_guard {

// ---------------------------------------------------------------- alarms

enum class AlarmKind : uint8_t {
    None,  // 0x00
    Info,  // 0x10 battery: the drive keeps running
    Halt,  // everything else: the drive has stopped
};

struct AlarmInfo {
    uint16_t code = 0;
    AlarmKind kind = AlarmKind::None;
    const char *id = "none";       // for BLE and serial
    // For BLE and the docs. The Error page has a shorter text of its own,
    // with a code (motor_safety_text::forAlarm).
    const char *title = "";        // short, for a header
    const char *message = "";      // what happened, in plain words
    const char *recovery = "";     // what to do
    bool rehome = false;           // the position can no longer be trusted
};

// The manual's alarm table (YZ-AIM v2.55, section "Status indication and
// alarm"). 0x14 cannot happen with the stall time (0x18's units digit) at 0,
// which is what this firmware always writes: it is shown as a fault to
// report, not as a normal stop.
inline AlarmInfo describeAlarm(uint16_t code) {
    AlarmInfo a;
    a.code = code;
    switch (code) {
        case 0x00:
            return a;
        case 0x10:
            a.kind = AlarmKind::Info;
            a.id = "battery";
            a.title = "Encoder battery";
            a.message = "Motor encoder battery is off. The motor keeps running.";
            a.recovery = "Nothing to do: homing finds the position each start.";
            return a;
        case 0x12:
            a.kind = AlarmKind::Halt;
            a.id = "overflow";
            a.title = "Motor fell behind";
            a.message = "Motor fell too far behind its target and stopped (alarm 0x12).";
            a.recovery = "Press to restart and re-home. If it stays, power-cycle the motor.";
            a.rehome = true;
            return a;
        case 0x14:
            a.kind = AlarmKind::Halt;
            a.id = "stall";
            a.title = "Motor stall alarm";
            a.message = "Motor stopped on a stall alarm (0x14). Stall alarms should be off.";
            a.recovery = "Press to restart. Please report this fault.";
            a.rehome = true;
            return a;
        case 0x15:
            a.kind = AlarmKind::Halt;
            a.id = "overvoltage";
            a.title = "Supply too high";
            a.message = "Supply voltage went too high while braking and the motor stopped (0x15).";
            a.recovery = "Power-cycle the motor. Use a bigger power supply or a brake resistor.";
            a.rehome = true;
            return a;
        default:
            a.kind = AlarmKind::Halt;
            a.id = "unknown";
            a.title = "Motor alarm";
            a.message = "Motor stopped on an unknown alarm.";
            a.recovery = "Press to restart. If it stays, power-cycle the motor.";
            a.rehome = true;
            return a;
    }
}

// Watches 0x0E. A halting alarm is reported once when it appears; the same
// code again is not news until it has cleared. The battery warning is never
// news to act on.
class AlarmWatch {
  public:
    // True when `code` is a halting alarm that was not there on the last
    // reading.
    bool update(uint16_t code) {
        const bool fresh = code != last_ && describeAlarm(code).kind == AlarmKind::Halt;
        last_ = code;
        if (fresh) ++count_;
        return fresh;
    }
    uint16_t code() const { return last_; }
    uint32_t count() const { return count_; }
    void reset() { last_ = 0; }

  private:
    uint16_t last_ = 0;
    uint32_t count_ = 0;
};

// --------------------------------------------------------------- thermal

struct ThermalConfig {
    float warnC = 60.0f;        // a message, nothing else
    float derateFromC = 65.0f;  // speed and cap start coming down
    float derateFullC = 75.0f;  // ...and are at their minimum here
    float stopC = 80.0f;        // play stops, cool-down page
    float resumeC = 60.0f;      // the cool-down page lets go
    float hysteresisC = 2.0f;   // a level is left this far below its start
    float minSpeedShare = 0.5f; // of the top speed, at derateFullC
    int minCapPercent = 50;     // Force Limit setting at derateFullC (100 = off)
    float smoothingMs = 2000;   // the register reads whole degrees
};

enum class Thermal : uint8_t { Unknown, Normal, Warm, Derating, Hot };

inline const char *thermalName(Thermal t) {
    switch (t) {
        case Thermal::Normal: return "normal";
        case Thermal::Warm: return "warm";
        case Thermal::Derating: return "derating";
        case Thermal::Hot: return "hot";
        default: return "unknown";
    }
}

class ThermalGuard {
  public:
    explicit ThermalGuard(const ThermalConfig &config = ThermalConfig{}) : c_(config) {}

    void setConfig(const ThermalConfig &config) { c_ = config; }
    const ThermalConfig &config() const { return c_; }

    void update(float tempC, uint32_t nowMs) {
        // The register's range is 0-100; anything else is a bad read.
        if (!std::isfinite(tempC) || tempC < -20.0f || tempC > 150.0f) return;
        if (!have_) {
            have_ = true;
            smoothed_ = tempC;
        } else {
            const float dt = static_cast<float>(nowMs - atMs_);
            const float k = c_.smoothingMs > 0 ? std::min(1.0f, dt / c_.smoothingMs) : 1.0f;
            smoothed_ += (tempC - smoothed_) * k;
        }
        atMs_ = nowMs;
        if (smoothed_ > peak_) peak_ = smoothed_;
        // Hot is latched: it lets go only at resumeC, after a cool-down.
        if (smoothed_ >= c_.stopC) hot_ = true;
        else if (smoothed_ <= c_.resumeC) hot_ = false;
        derating_ = smoothed_ >= c_.derateFromC ||
                    (derating_ && smoothed_ > c_.derateFromC - c_.hysteresisC);
        warm_ = smoothed_ >= c_.warnC || (warm_ && smoothed_ > c_.warnC - c_.hysteresisC);
    }

    Thermal level() const {
        if (!have_) return Thermal::Unknown;
        if (hot_) return Thermal::Hot;
        if (derating_) return Thermal::Derating;
        if (warm_) return Thermal::Warm;
        return Thermal::Normal;
    }

    // 0 at derateFromC (or below, or leaving it), 1 at derateFullC and
    // above, and while Hot.
    float derateFraction() const {
        if (!have_ || !(derating_ || hot_)) return 0.0f;
        if (hot_) return 1.0f;
        const float span = c_.derateFullC - c_.derateFromC;
        if (!(span > 0)) return 1.0f;
        return std::max(0.0f, std::min(1.0f, (smoothed_ - c_.derateFromC) / span));
    }

    float speedShare() const { return 1.0f - (1.0f - c_.minSpeedShare) * derateFraction(); }

    // The Force Limit setting the guard allows (100 = no limit from heat).
    int capPercent() const {
        const float f = derateFraction();
        if (!(f > 0)) return 100;
        return static_cast<int>(std::lround(100.0f - (100.0f - c_.minCapPercent) * f));
    }

    float temperatureC() const { return have_ ? smoothed_ : NAN; }
    float peakC() const { return have_ ? peak_ : NAN; }
    bool hot() const { return hot_; }

  private:
    ThermalConfig c_;
    bool have_ = false;
    float smoothed_ = 0;
    float peak_ = -1000.0f;
    uint32_t atMs_ = 0;
    bool hot_ = false;
    bool derating_ = false;
    bool warm_ = false;
};

// ---------------------------------------------------------------- supply

struct SupplyConfig {
    // Free-carriage top speed per volt of settled supply: 838 mm/s at
    // 19.2 V (43.6) on the Test Rig, rounded up so the cap only bites where
    // the carriage could not keep up anyway. ReachFit measures it.
    float reachMmSPerVolt = 46.0f;
    // Never cap the top speed below this, whatever the supply reads.
    float topSpeedFloorMmS = 300.0f;
    // Softer braking at the turn-round peaks. Off: with a minAccelShare of 1
    // no voltage changes an acceleration. Below 1 it softens from 1 at
    // softenFromVolts to minAccelShare at softenFullVolts, where the motor's
    // supply range ends. The start should leave a 24 V supply alone: on the
    // Test Rig one of 23.3 V rose to 29.7 V at Speed 80, which makes 31 to
    // 35 V at Speed 100 (calculated).
    float softenFromVolts = 33.0f;
    float softenFullVolts = motor_supply::maximumVolts;  // 36 V
    float minAccelShare = 1.0f;
    // The share comes back by this much per second once peaks are lower.
    float recoverSharePerS = 0.1f;
    // The peak tracker rises at once and falls this fast (V/s), so it holds
    // the turn-round peaks of a pattern between strokes.
    float peakDecayVoltsPerS = 1.0f;
    // A settled supply below this gets a message (the serial guard trips at
    // motor_supply::minimumVolts, 18 V).
    float lowWarnVolts = 18.5f;
};

class SupplyGuard {
  public:
    explicit SupplyGuard(const SupplyConfig &config = SupplyConfig{}) : c_(config) {}

    void setConfig(const SupplyConfig &config) { c_ = config; }
    const SupplyConfig &config() const { return c_; }

    void update(float volts, uint32_t nowMs) {
        if (!std::isfinite(volts) || volts < 5.0f || volts > 60.0f) return;
        settled_.sample(volts, nowMs);
        const float dt = have_ ? (nowMs - atMs_) / 1000.0f : 0.0f;
        if (!have_ || volts >= peak_) peak_ = volts;
        else peak_ = std::max(volts, peak_ - c_.peakDecayVoltsPerS * dt);
        // The share drops to where the peak asks at once and comes back
        // slowly, so a pattern does not brake hard again on the next stroke.
        const float wanted = shareForPeak(peak_);
        if (!have_ || wanted < share_) share_ = wanted;
        else share_ = std::min(wanted, share_ + c_.recoverSharePerS * dt);
        have_ = true;
        atMs_ = nowMs;
        if (peak_ > maxPeak_) maxPeak_ = peak_;
    }

    float shareForPeak(float peak) const {
        if (!(peak > c_.softenFromVolts)) return 1.0f;
        const float span = c_.softenFullVolts - c_.softenFromVolts;
        const float f = span > 0 ? std::min(1.0f, (peak - c_.softenFromVolts) / span) : 1.0f;
        return 1.0f - (1.0f - c_.minAccelShare) * f;
    }

    // The settled supply (drive_cap::SupplyAverage: the level between
    // turn-rounds, not their peaks). NAN before the first reading.
    float settledVolts() const { return settled_.volts(); }
    float peakVolts() const { return have_ ? peak_ : NAN; }
    float maxPeakVolts() const { return have_ ? maxPeak_ : NAN; }
    float accelShare() const { return have_ ? share_ : 1.0f; }
    bool softening() const { return have_ && share_ < 0.999f; }
    bool low() const {
        const float v = settledVolts();
        return std::isfinite(v) && v < c_.lowWarnVolts;
    }

    // The top speed the settled supply can reach, no higher than `maxMmS`.
    float topSpeedMmS(float maxMmS) const {
        const float v = settledVolts();
        if (!std::isfinite(v)) return maxMmS;
        const float reach = std::max(c_.topSpeedFloorMmS, v * c_.reachMmSPerVolt);
        return std::min(maxMmS, reach);
    }

  private:
    SupplyConfig c_;
    drive_cap::SupplyAverage settled_;
    bool have_ = false;
    float peak_ = 0;
    float maxPeak_ = 0;
    float share_ = 1.0f;
    uint32_t atMs_ = 0;
};

// Measures reachMmSPerVolt on the machine: while the drive's output is at
// the end of its range (|0x13| >= dutyAtLeast), the carriage is going as
// fast as the supply lets it, so speed over volts is the reach. Keeps the
// highest such sample; report only, it changes nothing.
class ReachFit {
  public:
    static constexpr float dutyAtLeast = 95.0f;
    static constexpr float speedAtLeastMmS = 200.0f;

    void sample(float dutyPercent, float volts, float speedMmS) {
        if (!std::isfinite(dutyPercent) || !std::isfinite(volts) || !std::isfinite(speedMmS)) return;
        if (std::fabs(dutyPercent) < dutyAtLeast || std::fabs(speedMmS) < speedAtLeastMmS || volts < 5.0f)
            return;
        const float reach = std::fabs(speedMmS) / volts;
        if (reach > best_) {
            best_ = reach;
            bestSpeed_ = std::fabs(speedMmS);
            bestVolts_ = volts;
        }
        ++samples_;
    }
    float mmSPerVolt() const { return samples_ ? best_ : NAN; }
    float speedMmS() const { return samples_ ? bestSpeed_ : NAN; }
    float volts() const { return samples_ ? bestVolts_ : NAN; }
    uint32_t samples() const { return samples_; }
    void reset() { *this = ReachFit{}; }

  private:
    float best_ = 0;
    float bestSpeed_ = 0;
    float bestVolts_ = 0;
    uint32_t samples_ = 0;
};

// ------------------------------------------------------ the speed ceiling

// The top speed the moves may use: the lower of the heat's share of the
// machine's top speed and what the supply reaches. It falls at once and
// rises at most `riseMmSPerS`, so a lifted limit never makes the carriage
// jump.
class SpeedCeiling {
  public:
    static constexpr float riseMmSPerS = 100.0f;

    float update(float wantedMmS, uint32_t nowMs) {
        if (!std::isfinite(wantedMmS) || wantedMmS < 0) return value_;
        if (!have_ || wantedMmS <= value_) value_ = wantedMmS;
        else value_ = std::min(wantedMmS, value_ + riseMmSPerS * (nowMs - atMs_) / 1000.0f);
        have_ = true;
        atMs_ = nowMs;
        return value_;
    }
    float value() const { return value_; }
    void reset() { have_ = false; }

  private:
    bool have_ = false;
    float value_ = 0;
    uint32_t atMs_ = 0;
};

// Applied to every move a play mode sends (services/motorMotion.cpp), in
// steps per second: never above the ceiling, and acceleration scaled by the
// supply's share. 0 = no ceiling. At least 1 step/s^2 stays, so a move can
// always be planned.
inline uint32_t clampSpeedHz(uint32_t requestedHz, uint32_t ceilingHz) {
    return ceilingHz != 0 && requestedHz > ceilingHz ? ceilingHz : requestedHz;
}

// Whether the ceiling really slows a move of `steps` down. A short one never
// gets up to the speed it was asked for: with its acceleration it reaches the
// square root of acceleration times distance at most.
inline bool heldBack(uint32_t askedHz, uint32_t givenHz, int32_t acceleration, int32_t steps) {
    if (givenHz >= askedHz) return false;
    const float given = static_cast<float>(givenHz);
    return given * given < static_cast<float>(acceleration) * std::fabs(static_cast<float>(steps));
}

inline int32_t scaleAcceleration(int32_t requested, float share) {
    if (requested <= 0 || !(share < 1.0f)) return requested;
    const float scaled = requested * std::max(0.05f, share);
    return scaled < 1.0f ? 1 : static_cast<int32_t>(scaled);
}

// The same for the pulse driver, which may be in the middle of a move. It
// brakes with this value too, and it planned where to begin when the move got
// its target: a move that is given a softer one on the way, together with the
// same target, runs past it (80 mm in 300 ms at a share of 0.4: by up to
// 55 mm). So while it plans a move, the share takes nothing away from
// `planned`, what the driver has now. The softer share is for the next move
// from rest.
inline int32_t accelerationForMove(int32_t requested, float share, bool moving, uint32_t planned) {
    const int32_t softer = scaleAcceleration(requested, share);
    if (!moving || softer >= requested) return softer;
    if (planned >= static_cast<uint32_t>(requested)) return requested;
    return std::max(softer, static_cast<int32_t>(planned));
}

// ------------------------------------------------------------- summary

// What the guard is doing, most serious first, for the play screen's header
// and the BLE state. "ok" when nothing.
enum class Notice : uint8_t { Ok, Alarm, Hot, Derating, Softening, LowSupply, Warm, TopSpeed };

inline const char *noticeId(Notice n) {
    switch (n) {
        case Notice::Alarm: return "alarm";
        case Notice::Hot: return "hot";
        case Notice::Derating: return "derating";
        case Notice::Softening: return "softDecel";
        case Notice::LowSupply: return "lowSupply";
        case Notice::Warm: return "warm";
        case Notice::TopSpeed: return "topSpeed";
        default: return "ok";
    }
}

struct NoticeInput {
    uint16_t alarm = 0;
    Thermal thermal = Thermal::Unknown;
    bool softening = false;
    bool lowSupply = false;
    bool topSpeedCapped = false;  // the supply's cap is below the machine's top speed
};

inline Notice notice(const NoticeInput &in) {
    if (describeAlarm(in.alarm).kind == AlarmKind::Halt) return Notice::Alarm;
    if (in.thermal == Thermal::Hot) return Notice::Hot;
    if (in.thermal == Thermal::Derating) return Notice::Derating;
    if (in.softening) return Notice::Softening;
    if (in.lowSupply) return Notice::LowSupply;
    if (in.thermal == Thermal::Warm) return Notice::Warm;
    if (in.topSpeedCapped) return Notice::TopSpeed;
    return Notice::Ok;
}

// What holds the play back, below the speed that is set. The header says so
// only while it is true, and `slowedHoldMs` longer: many patterns have a fast
// stroke one way and a slow one back.
enum class SlowedBy : uint8_t { Nothing, Heat, Supply };
constexpr uint32_t slowedHoldMs = 3000;

// The lower of the two holds it back. The ceiling rises slowly after either
// has let go; only a supply can let go that fast.
inline SlowedBy slowedBy(float heatMmS, float supplyMmS, float topMmS) {
    return heatMmS < topMmS && heatMmS <= supplyMmS ? SlowedBy::Heat : SlowedBy::Supply;
}

// On the play screen the guard's header takes turns with the mode's own, which
// says how to stop a drawing. `sinceMs`: since the guard has something to say.
constexpr uint32_t headerTurnMs = 3000;
inline bool guardHasHeader(uint32_t sinceMs) { return sinceMs / headerTurnMs % 2 == 0; }

// The play screen's header while the guard has something to say (fits the
// header: at most 21 characters). Empty for Ok, and for a TopSpeed that holds
// nothing back.
inline void headerText(Notice n, SlowedBy slowed, float tempC, float volts, char *out, size_t size) {
    const int t = std::isfinite(tempC) ? static_cast<int>(std::lround(tempC)) : 0;
    const int v = std::isfinite(volts) ? static_cast<int>(std::lround(volts)) : 0;
    if (slowed != SlowedBy::Nothing && n != Notice::Alarm && n != Notice::Hot) {
        if (slowed == SlowedBy::Heat) snprintf(out, size, "Hot %dC: slowed", t);
        else snprintf(out, size, "Supply %dV: slowed", v);
        return;
    }
    switch (n) {
        case Notice::Alarm: snprintf(out, size, "Motor alarm"); break;
        case Notice::Hot:
        case Notice::Derating: snprintf(out, size, "Motor hot %dC", t); break;
        case Notice::Softening: snprintf(out, size, "%dV: soft braking", v); break;
        case Notice::LowSupply: snprintf(out, size, "Low supply %dV", v); break;
        case Notice::Warm: snprintf(out, size, "Motor warm %dC", t); break;
        default:
            if (size) out[0] = '\0';
            break;
    }
}

}  // namespace drive_guard
