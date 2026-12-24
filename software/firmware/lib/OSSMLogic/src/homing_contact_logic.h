#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "motor_supply.h"

// What a homing pass makes of its readings (src/ossm/homing/homing.cpp): when
// a missing reading or a drive alarm ends it, how often it touches each stop,
// and whether the supply is good enough to start. No hardware dependencies:
// testable on the native platform.

namespace homing_contact {

// ------------------------------------------------- the board's own sensor

// What the board's current sensor reads while the motor presses on nothing, in
// percent. It is measured at rest, before a pass. A 57AIM30 can press on a stop
// at that moment and through a restart of the board, and nothing shows it on a
// board without a HAT. As soon as the carriage gets free the motor draws
// clearly less, and that lower level takes the place of the measured one.
class LevelAtRest {
  public:
    explicit LevelAtRest(float measured = 0) : level_(measured), average_(measured) {}

    float level() const { return level_; }

    // Takes every reading of a seek. True when the level went down.
    bool update(float percent) {
        average_ += (percent - average_) / readings;
        if (!(average_ < level_ - clearlyLess)) return false;
        level_ = average_;
        return true;
    }

  private:
    static constexpr float readings = 64;  // one a millisecond
    // A carriage that runs free draws more than one at rest: up to 1.5 above
    // it in 16 homes (Test Rig, 2026-12-23).
    static constexpr float clearlyLess = 2.0f;
    float level_;
    float average_;
};

// How hard the carriage pushes by that sensor: the lowest of the last three
// readings, so that a spike of up to 2 ms is no contact.
class PushOnBoard {
  public:
    // Takes one reading a millisecond, in percent above the level at rest.
    float update(float percent) {
        const float lowest = std::min(percent, std::min(last_, beforeLast_));
        beforeLast_ = last_;
        last_ = percent;
        return lowest;
    }

  private:
    float last_ = 0;
    float beforeLast_ = 0;
};

// A stop counts from a rise of this many percent when the pass looks at a place
// for the second time, because a weaker push than a stop needs went on there
// (WeakPush). A carriage that runs free draws up to 1.5 (Test Rig, 2026-12-23).
constexpr float weakStopPercent = 3.0f;

// And from this many where the carriage still pushed in front of a stop that had
// counted from 6. A stop that only just reaches those 6 never shows this much.
constexpr float clearStopPercent = 7.5f;

// Where a seek first felt a push that stayed under the limit of a stop. Some
// machines push so weakly that an end stop raises the board's reading by less:
// 4.07 percent on one of them, where a stop counts from 6 (rad-app#3716).
//
// Only the first such push counts. The carriage never gets past a stop, but the
// command runs on, and the servo may let go and press again later: a place that
// is noted then lies behind the stop.
class WeakPush {
  public:
    // Takes every reading of a pass's seeks, in percent above the level at rest.
    void update(float mm, float percent) {
        if (seen_ || !std::isfinite(percent)) return;
        if (percent < weakStopPercent) {
            if (std::fabs(mm - lastMm_) > gapMm) pushing_ = false;
            return;
        }
        if (!pushing_) {
            pushing_ = true;
            fromMm_ = mm;
            highest_ = 0;
        }
        lastMm_ = mm;
        highest_ = std::fmax(highest_, percent);
        seen_ = std::fabs(mm - fromMm_) >= lengthMm && highest_ >= clearlyPercent;
    }

    // One that went on for long enough.
    bool seen() const { return seen_; }
    // One that goes on now, or has been seen.
    bool pushing() const { return pushing_; }
    // Where the command stood when it began.
    float fromMm() const { return fromMm_; }
    float highest() const { return highest_; }

    // Back in front of it, at rest: has the carriage come free? One that still
    // presses shows at least half of the push (a 57AIM30 gives up half of its
    // current after some seconds).
    static bool freeAgain(float percent) { return percent < clearlyPercent * 0.4f; }

  private:
    // A stiff spot on the rail is shorter. At 25 mm/s this takes 0.4 s, and a
    // 57AIM30 presses for some seconds before it lets go.
    static constexpr float lengthMm = 10.0f;
    // A reading that falls for less than this belongs to the same push.
    static constexpr float gapMm = 1.0f;
    // A push that only just gets over the limit may have begun long before it
    // shows, with the command far behind the stop by then.
    static constexpr float clearlyPercent = 3.5f;
    bool seen_ = false;
    bool pushing_ = false;
    float fromMm_ = 0;
    float lastMm_ = 0;
    float highest_ = 0;
};

// ------------------------------------------------- the servo's readings

// The servo's newest reading, as the homing task finds it.
struct Look {
    bool available = false;  // the servo has answered at all
    uint32_t ageMs = 0;
    uint32_t sequence = 0;   // another one with every reading
    uint16_t alarm = 0;      // register 0x0E
};

enum class Verdict : uint8_t {
    Good,   // use this reading
    Wait,   // none to use at this moment: go on without it
    Lost,   // none for too long: the home ends
    Alarm,  // the servo has stopped with an alarm: the home ends
};

struct WatchTuning {
    // An older reading says nothing about the carriage's load now.
    uint32_t lateMs = 100;
    // How long a home goes on without a reading, so that one lost reply does
    // not end it (Alex, 2026-12-15). The motor guard is stricter: it stops
    // the pulses 250 ms after the last reading (step_dir_interlock.h).
    uint32_t patienceMs = 300;
    // An alarm ends the home once this many different readings in a row carry
    // one. A single odd alarm word came with a knock on an end stop.
    uint8_t alarmReadings = 2;
};

// The encoder battery's warning. The motor runs on with it.
constexpr uint16_t batteryWarning = 0x10;

inline bool alarmStopsMotor(uint16_t alarm) { return alarm != 0 && alarm != batteryWarning; }

class ReadingWatch {
  public:
    explicit ReadingWatch(WatchTuning tuning = {}) : tuning_(tuning) {}

    // Call with every look, also when it finds the same reading again.
    Verdict look(const Look &seen, uint32_t nowMs) {
        if (!seen.available || seen.ageMs > tuning_.lateMs) {
            if (!missing_) {
                missing_ = true;
                missingSinceMs_ = nowMs;
            }
            return static_cast<uint32_t>(nowMs - missingSinceMs_) < tuning_.patienceMs
                       ? Verdict::Wait
                       : Verdict::Lost;
        }
        missing_ = false;
        if (!alarmStopsMotor(seen.alarm)) {
            alarms_ = 0;
            return Verdict::Good;
        }
        if (alarms_ == 0 || seen.sequence != alarmSequence_) {
            alarmSequence_ = seen.sequence;
            alarm_ = seen.alarm;
            if (alarms_ < UINT8_MAX) ++alarms_;
        }
        return alarms_ >= tuning_.alarmReadings ? Verdict::Alarm : Verdict::Good;
    }

    // The alarm code of the last reading that carried one.
    uint16_t alarm() const { return alarm_; }

  private:
    WatchTuning tuning_;
    bool missing_ = false;
    uint32_t missingSinceMs_ = 0;
    uint8_t alarms_ = 0;
    uint32_t alarmSequence_ = 0;
    uint16_t alarm_ = 0;
};

// ------------------------------------------------- touches

// How often a pass touches its stop. The second, slow touch shows a belt that
// skipped a tooth at the first one, and a first one that was no stop at all.
//
// A bench gets one touch: an independent guard on the servo's bus takes a
// second contact at the same end for a carriage that runs into its stop again
// and again, and switches the motor off. The firmware sees such a guard as
// another master on the bus. With the HAT switched off for good over USB
// (`hat off`), which only a bench does, it can't see one, so that counts as a
// bench too. A single restart without the HAT, which the Error page offers, is
// a customer's machine.
struct Touches {
    uint8_t perStop;
    const char *why;  // for the log
};

inline Touches touches(bool anotherMasterOnTheBus, bool hatOff, bool hatOffForThisBootOnly) {
    if (anotherMasterOnTheBus) return {1, "shared-bus"};
    if (hatOff && !hatOffForThisBootOnly) return {1, "hat-off"};
    return {2, "normal"};
}

// ------------------------------------------------- supply

// The supply is judged only while the carriage stands free, before each pass.
// Pressing on a stop pulls a 19 V supply down to 15 or 16 V for a moment
// (bench, 2026-12-15); that is no fault. A supply that is too weak for the
// motor, such as one of 12 V, reads low at rest as well.
enum class Supply : uint8_t {
    Good,
    Wait,     // low, but it may still be recovering from the last move
    TooWeak,  // low for too long: the home ends before anything moves
};

class RestingSupply {
  public:
    explicit RestingSupply(uint32_t recoveryMs = 1000) : recoveryMs_(recoveryMs) {}

    Supply look(float volts, uint32_t nowMs) {
        if (volts >= motor_supply::minimumVolts) {
            low_ = false;
            return Supply::Good;
        }
        if (!low_) {
            low_ = true;
            lowSinceMs_ = nowMs;
        }
        return static_cast<uint32_t>(nowMs - lowSinceMs_) < recoveryMs_ ? Supply::Wait
                                                                        : Supply::TooWeak;
    }

  private:
    uint32_t recoveryMs_;
    bool low_ = false;
    uint32_t lowSinceMs_ = 0;
};

// ------------------------------------------------- free travel

// The highest reading of a pass while its carriage ran free, for the log. It
// shows how far a machine's own friction and noise stay below the level that
// counts as a stop. The last two to four millimetres before the contact belong
// to the contact and are left out.
class FreeTravelPeak {
  public:
    void update(float mm, float reading) {
        if (!std::isfinite(reading)) return;
        if (!started_) {
            started_ = true;
            sectionMm_ = mm;
        } else if (std::fabs(mm - sectionMm_) >= lengthMm) {
            // fmax takes the other value where one is NAN.
            peak_ = std::fmax(peak_, before_);
            before_ = now_;
            now_ = NAN;
            sectionMm_ = mm;
        }
        now_ = std::fmax(now_, reading);
    }

    // NAN when the carriage has not travelled far enough to tell.
    float value() const { return peak_; }
    // The highest of all, the contact included.
    float highest() const { return std::fmax(peak_, std::fmax(before_, now_)); }

  private:
    static constexpr float lengthMm = 2.0f;
    bool started_ = false;
    float sectionMm_ = 0;
    float peak_ = NAN;    // every section but the last two
    float before_ = NAN;  // the section before this one
    float now_ = NAN;
};

}  // namespace homing_contact
