#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

// Force Limit enforced inside the servo: pure logic, no hardware.
//
// The 57AIM30 has a "maximum output" register (0x18). It caps the drive's
// output (PWM duty, the value register 0x13 reports), in RAM, in STEP/DIR
// control too. With the cap low, a carriage that meets an obstacle stops
// there and presses at the cap, the drive keeps the STEP pulses it could not
// follow, and the carriage rejoins the pattern when the pattern comes back.
// Nothing in the firmware has to notice the contact for the push to be
// bounded, which the current-reading limiter (force_limit_logic.h) cannot
// offer: it reacts after the current has risen.
//
// The firmware keeps two caps:
//
//   pressing    stall output for the Force Limit setting. Applied at every
//               speed while the carriage extends or stands, and on the way
//               back of a fast pattern.
//   retracting  the drive's own value, on the way back of a slow pattern and
//               whenever a retraction is being held in: whatever resists it
//               cannot keep the carriage in.
//
// The pressing cap does not rise with the pattern's speed. It did at first,
// on a measurement at a 12 % cap where the carriage topped out near 75 mm/s,
// and a fast stroke then met an obstacle with the drive's own output (3.3 to
// 3.9 A of supply current into a padded wall at 400 mm/s). Measured on Test
// Rig Thailand, 2026-12-08: with the cap flat at 14 or 17 % a free carriage
// still reaches 807 mm/s over full strokes, and the same wall contacts peak
// at 0.24 to 0.87 A, which from 580 mm/s up is what free travel draws. At an
// 11 % cap (a 10 % Force Limit) the cap does limit speed, to 55 to 65 mm/s
// outwards: at a low setting the limit also slows the machine.
//
// Measured on Test Rig Thailand (57AIM30, 19.2 V, 2026-12-07): a stalled
// carriage draws about (0.0468 x (output % - 6.3))^2 A of supply current.
namespace drive_cap {

// Register 0x18: tenths of a percent, 0 to 609. Its units digit is the stall
// alarm time in seconds (0 = no alarm), so a cap is always a whole percent.
constexpr uint16_t minimumRegister = 50;
constexpr uint16_t maximumRegister = 600;
constexpr uint16_t outputCapRegister = 0x18;

struct Model {
    float stallOffsetPercent = 6.3f;     // output that only just presses
    float rootAmpsPerPercent = 0.0468f;  // sqrt(supply A) per percent above it
    float referenceVolts = 19.2f;        // supply the numbers were measured at
};

// Output buys current through the supply voltage: the same push needs less
// output on a stiffer supply. Readings outside a plausible range change
// nothing.
inline float voltageScale(const Model &model, float volts) {
    if (!std::isfinite(volts) || volts < 12.0f || volts > 60.0f) return 1.0f;
    return model.referenceVolts / volts;
}

// Output that holds `stallAmps` of supply current against a stop.
inline float pressPercent(const Model &model, float stallAmps, float volts) {
    if (!std::isfinite(stallAmps) || stallAmps <= 0) return NAN;
    return (model.stallOffsetPercent + std::sqrt(stallAmps) / model.rootAmpsPerPercent) *
           voltageScale(model, volts);
}

// The supply voltage the cap is scaled by: the settled level, not each
// reading. A fast pattern pumps the supply up at every turn-round (19 to
// 25 V on a 19 V machine), and a cap that followed it was rewritten four
// times a second, which slowed the encoder readings and lost some writes.
class SupplyAverage {
  public:
    static constexpr uint32_t settleMs = 2000;

    void reset() { have_ = false; }

    void sample(float volts, uint32_t nowMs) {
        if (!std::isfinite(volts) || volts < 12.0f || volts > 60.0f) return;
        if (!have_) {
            have_ = true;
            volts_ = volts;
        } else {
            const uint32_t elapsed = nowMs - atMs_;
            volts_ += (volts - volts_) * (elapsed >= settleMs ? 1.0f : elapsed / static_cast<float>(settleMs));
        }
        atMs_ = nowMs;
    }

    // NAN until a reading has arrived: the cap is then not scaled.
    float volts() const { return have_ ? volts_ : NAN; }

  private:
    bool have_ = false;
    float volts_ = 0;
    uint32_t atMs_ = 0;
};

// The register value for a cap in percent, never above the drive's own
// (`original`, as read from the drive before the first write) and never below
// the lowest cap that still moves a carriage.
inline uint16_t toRegister(float percent, uint16_t original) {
    if (original > maximumRegister + 9) original = maximumRegister;
    if (!std::isfinite(percent)) return original;
    const float whole = std::ceil(percent);
    if (whole * 10.0f >= static_cast<float>(original - original % 10)) return original;
    const uint16_t value = whole <= 0 ? 0 : static_cast<uint16_t>(whole) * 10;
    return value < minimumRegister ? minimumRegister : value;
}

// The highest speed a ramped move will reach: its cruise speed, or less when
// the distance left is too short to get there.
inline float plannedPeakMmS(float speedNowMmS, float cruiseMmS, float accelMmS2, float remainingMm) {
    cruiseMmS = std::fabs(cruiseMmS);
    speedNowMmS = std::fabs(speedNowMmS);
    if (!(accelMmS2 > 0) || !std::isfinite(remainingMm)) return cruiseMmS;
    const float reach = std::sqrt(accelMmS2 * std::fabs(remainingMm) + 0.5f * speedNowMmS * speedNowMmS);
    const float peak = reach > speedNowMmS ? reach : speedNowMmS;
    return peak < cruiseMmS ? peak : cruiseMmS;
}

// How fast the pattern is: the highest speed and acceleration of the move in
// progress and of the recent past, held for `holdMs` and then released over
// `releaseMs`. The speed tells a slow pattern from a fast one
// (RetractDetector); the acceleration is not used while the cap is flat. Two sources feed it. The step counter, sampled
// every few milliseconds, gives what was commanded (speed is the travel over
// `speedWindowMs`, acceleration the gain between two such windows). A ramped
// move also says where it is going before it gets there (plan()).
class Envelope {
  public:
    static constexpr uint32_t speedWindowMs = 20;
    static constexpr uint32_t holdMs = 1500;
    static constexpr uint32_t releaseMs = 1000;

    void reset() { *this = Envelope{}; }

    // `positionMm` is the commanded position in any fixed frame.
    void sample(float positionMm, uint32_t nowMs) {
        if (!have_) {
            have_ = true;
            windowAtMs_ = nowMs;
            windowPosition_ = positionMm;
            return;
        }
        const uint32_t elapsed = nowMs - windowAtMs_;
        if (elapsed < speedWindowMs) return;
        const float seconds = elapsed / 1000.0f;
        const float speed = (positionMm - windowPosition_) / seconds;
        windowAtMs_ = nowMs;
        windowPosition_ = positionMm;
        // A step larger than the machine can travel is the counter being
        // set (a frame change), not motion.
        if (std::fabs(speed) > 3000.0f) {
            haveSpeed_ = false;
            speed_ = 0;
            return;
        }
        // Slowing down costs no output: only a gain in speed counts.
        const float gain = haveSpeed_ ? (std::fabs(speed) - std::fabs(speed_)) / seconds : 0.0f;
        haveSpeed_ = true;
        speed_ = speed;
        hold(speedPeak_, speedPeakAtMs_, std::fabs(speed), nowMs, elapsed);
        hold(accelPeak_, accelPeakAtMs_, gain > 0 ? gain : 0.0f, nowMs, elapsed);
    }

    // The move in progress will reach `peakSpeedMmS` at `accelMmS2`.
    void plan(float peakSpeedMmS, float accelMmS2, uint32_t nowMs) {
        if (std::isfinite(peakSpeedMmS)) hold(speedPeak_, speedPeakAtMs_, std::fabs(peakSpeedMmS), nowMs, 0);
        if (std::isfinite(accelMmS2)) hold(accelPeak_, accelPeakAtMs_, std::fabs(accelMmS2), nowMs, 0);
    }

    float speedMmS() const { return speed_; }         // signed, latest window
    float peakSpeedMmS() const { return speedPeak_; }
    float peakAccelMmS2() const { return accelPeak_; }

  private:
    static void hold(float &peak, uint32_t &peakAtMs, float value, uint32_t nowMs, uint32_t elapsedMs) {
        if (value >= peak) {
            peak = value;
            peakAtMs = nowMs;
        } else if (nowMs - peakAtMs > holdMs) {
            peak -= (peak - value) * (elapsedMs >= releaseMs ? 1.0f : elapsedMs / static_cast<float>(releaseMs));
        }
    }

    bool have_ = false;
    bool haveSpeed_ = false;
    uint32_t windowAtMs_ = 0;
    float windowPosition_ = 0;
    float speed_ = 0;
    float speedPeak_ = 0;
    float accelPeak_ = 0;
    uint32_t speedPeakAtMs_ = 0;
    uint32_t accelPeakAtMs_ = 0;
};

// The commanded position a few readings ago. An encoder reading is up to a
// poll period old; comparing it with the position commanded at the reading's
// own time keeps a fast, free stroke from looking like a carriage left behind.
class CommandHistory {
  public:
    static constexpr size_t capacity = 64;

    void reset() { count_ = 0; }

    void add(float positionMm, uint32_t atMs) {
        times_[next_] = atMs;
        positions_[next_] = positionMm;
        next_ = (next_ + 1) % capacity;
        if (count_ < capacity) ++count_;
    }

    // Position commanded at `atMs`, interpolated. False when the history does
    // not reach back that far or `atMs` is ahead of it.
    bool at(uint32_t atMs, float &positionMm) const {
        if (count_ < 2) return false;
        size_t newer = (next_ + capacity - 1) % capacity;
        if (static_cast<int32_t>(atMs - times_[newer]) > 0) return false;
        for (size_t step = 1; step < count_; ++step) {
            const size_t older = (newer + capacity - 1) % capacity;
            if (static_cast<int32_t>(atMs - times_[older]) >= 0) {
                const uint32_t span = times_[newer] - times_[older];
                const float share = span ? static_cast<float>(atMs - times_[older]) / span : 0.0f;
                positionMm = positions_[older] + (positions_[newer] - positions_[older]) * share;
                return true;
            }
            newer = older;
        }
        return false;
    }

  private:
    uint32_t times_[capacity] = {};
    float positions_[capacity] = {};
    size_t next_ = 0;
    size_t count_ = 0;
};

struct PressTuning {
    // A free carriage trails its command by about 17 ms of travel (measured:
    // 1 mm at 65 mm/s, 2 mm at 115, 3.5 mm at 200). Beyond this it is held.
    float lagMm = 1.5f;
    float lagSecondsOfSpeed = 0.03f;
    // ...and it is not moving the way it was told to.
    float stalledMmS = 3.0f;
    float stalledShareOfSpeed = 0.25f;
    // ...and it is not picking up speed towards the command. A motor at the
    // end of its supply voltage trails a fast pattern by a long way and is
    // slow, or still coming back, for a reading or two at each turn-round,
    // which reads like a carriage left behind. It is gaining speed hard
    // then; a held carriage is not. Measured on a 19 V machine, 2026-12-08:
    // Simple Penetration at 100 % trailed by 60 mm and turned round at
    // 9000 to 47000 mm/s2, and that was taken for a hold ten times in
    // seven seconds.
    float catchingUpMmS2 = 5000.0f;
    uint8_t samples = 2;
    // Pressing ends when the command has come back to the carriage.
    float releaseLagMm = 0.75f;
    // A retraction gets the drive's own cap only once the command is this
    // far behind the carriage, so the drive is pulling back and no longer
    // closing up on what holds it. Measured on a wall, 2026-12-07: raising
    // the cap with the command still 0.5 mm ahead pushed the carriage 0.55 mm
    // further in at three times the limit for 30 ms. A free retraction
    // trails by 17 ms of travel, so this is passed above 15 mm/s; below
    // that the running cap carries it unless something holds it back.
    float behindLagMm = 0.25f;
    // The stored move is bounded: beyond this the mode stops feeding steps
    // and waits for the pattern to return (a hold).
    float holdLagMm = 3.0f;
    // A mode that cannot wait (a drawn pattern) is braked beyond this.
    float brakeLagMm = 30.0f;
};

// Whether the carriage is held short of the commanded position while
// extending. All values are along the extension axis: + is further out.
class PressDetector {
  public:
    explicit PressDetector(PressTuning tuning = {}) : tuning_(tuning) {}

    void reset() {
        pressing_ = false;
        over_ = 0;
        lag_ = 0;
        haveSample_ = false;
    }

    // One encoder reading. `lagMm` is commanded minus measured position at
    // the reading's own time, `commandedMmS` the commanded speed then, and
    // `measuredMmS` the carriage's own speed, `gainMmS2` how fast that speed
    // is rising (NAN when there is no earlier speed to compare with). Returns
    // true while pressing.
    bool sample(uint32_t sequence, float lagMm, float commandedMmS, float measuredMmS,
                float gainMmS2 = NAN) {
        if (haveSample_ && sequence == lastSequence_) return pressing_;
        haveSample_ = true;
        lastSequence_ = sequence;
        if (!std::isfinite(lagMm) || !std::isfinite(commandedMmS) || !std::isfinite(measuredMmS)) {
            over_ = 0;
            return pressing_;
        }
        lag_ = lagMm;
        if (pressing_) {
            if (lagMm < tuning_.releaseLagMm) {
                pressing_ = false;
                over_ = 0;
            }
            return pressing_;
        }
        const float speed = std::fabs(commandedMmS);
        const bool behind = lagMm > tuning_.lagMm + tuning_.lagSecondsOfSpeed * speed;
        const float stalled = tuning_.stalledMmS > tuning_.stalledShareOfSpeed * speed
                                  ? tuning_.stalledMmS : tuning_.stalledShareOfSpeed * speed;
        const bool catchingUp = std::isfinite(gainMmS2) && gainMmS2 > tuning_.catchingUpMmS2;
        if (behind && measuredMmS < stalled && !catchingUp) {
            if (over_ < UINT8_MAX) ++over_;
            if (over_ >= tuning_.samples) {
                pressing_ = true;
                ++presses_;
            }
        } else {
            over_ = 0;
        }
        return pressing_;
    }

    bool pressing() const { return pressing_; }
    float lagMm() const { return lag_; }
    // The stored move has reached the bound: stop feeding steps and wait.
    bool holdDue() const { return pressing_ && lag_ > tuning_.holdLagMm; }
    bool brakeDue() const { return pressing_ && lag_ > tuning_.brakeLagMm; }
    uint32_t presses() const { return presses_; }

  private:
    PressTuning tuning_;
    bool pressing_ = false;
    bool haveSample_ = false;
    uint8_t over_ = 0;
    uint32_t lastSequence_ = 0;
    float lag_ = 0;
    uint32_t presses_ = 0;
};

// A retraction gets the drive's own cap, so that whatever resists it cannot
// keep the carriage in. It is raised only once the command is on its way back
// AND has passed the carriage (PressTuning::behindLagMm): while the commanded
// position is still ahead of a held carriage the drive is still pushing out,
// and a higher cap would push harder. A fast pattern keeps the pressing cap
// on the way back (the cap could not be lowered again before the next
// extension gets going) unless the carriage is being held in: the command is
// well behind it and it is standing still. A carriage that is only late is
// not held in. Under a flat cap a fast pattern runs half a stroke ahead of
// the carriage, so the command is already coming back while the carriage is
// still on its way out; raising the cap then met a padded wall with the
// drive's own output twice in 25 contacts at 720 to 810 mm/s (2026-12-08).
class RetractDetector {
  public:
    static constexpr float commandedMmS = -2.0f;
    static constexpr float maximumPatternMmS = 150.0f;

    void reset() { count_ = 0; }

    // Once per new encoder reading. `commanded` is the commanded speed along
    // the extension axis (retraction is negative), `lagMm` commanded minus
    // measured position, `measuredMmS` the carriage's own speed and
    // `gainMmS2` how fast that speed is rising (NAN when not known).
    bool sample(float commanded, float lagMm, float patternPeakMmS, bool pressing, float measuredMmS,
                float gainMmS2, const PressTuning &tuning = {}) {
        const bool back = !pressing && commanded < commandedMmS && lagMm < -tuning.behindLagMm;
        const float speed = std::fabs(commanded);
        const float stalled = tuning.stalledMmS > tuning.stalledShareOfSpeed * speed
                                  ? tuning.stalledMmS : tuning.stalledShareOfSpeed * speed;
        // Turning round towards the command is not standing still.
        const bool comingBack = std::isfinite(gainMmS2) && gainMmS2 < -tuning.catchingUpMmS2;
        const bool heldIn = lagMm < -(tuning.lagMm + tuning.lagSecondsOfSpeed * speed) &&
                            std::isfinite(measuredMmS) && std::fabs(measuredMmS) < stalled && !comingBack;
        const bool retracting = back && (patternPeakMmS <= maximumPatternMmS || heldIn);
        if (!retracting) count_ = 0;
        else if (count_ < 2) ++count_;
        return count_ >= 2;
    }

    // The command stopped retracting between two readings: lower at once.
    void commanded(float commanded) {
        if (commanded >= commandedMmS) count_ = 0;
    }

    bool retracting() const { return count_ >= 2; }

  private:
    uint8_t count_ = 0;
};

// The cap to ask the drive for, in register units.
//   limitAmps     the Force Limit's supply current ceiling (NAN = off)
//   original      the drive's own register value
// `pressShare` keeps the stalled reading under the ceiling so the
// current-reading chart and gauge sit just below their limit line.
// The same cap at every speed: see the top of this file.
inline uint16_t select(const Model &model, float limitAmps, uint16_t original, float volts,
                       bool retracting, float pressShare = 0.8f) {
    if (!std::isfinite(limitAmps) || limitAmps <= 0 || retracting) return original;
    return toRegister(pressPercent(model, limitAmps * pressShare, volts), original);
}

// When to send the next write. One write costs about as much bus time as one
// telemetry read, so writes are spaced, a change that follows a contact or
// the end of a retraction goes first, and a cap that only drifts with the
// supply voltage waits for a whole step.
class Writer {
  public:
    static constexpr uint32_t spacingMs = 40;
    static constexpr uint32_t retryMs = 250;
    static constexpr uint16_t relaxStep = 20;  // two percent

    void reset() { *this = Writer{}; }

    // `known` is the drive's value (0 = unknown). True when `wanted` should
    // be written now.
    bool due(uint16_t wanted, uint16_t known, bool urgent, uint32_t nowMs) const {
        if (wanted == 0 || wanted == known) return false;
        if (failed_ && nowMs - attemptAtMs_ < retryMs) return false;
        if (attempted_ && nowMs - attemptAtMs_ < spacingMs) return false;
        if (urgent || known == 0) return true;
        return (wanted > known ? wanted - known : known - wanted) >= relaxStep;
    }

    void attempted(bool confirmed, uint32_t nowMs) {
        attempted_ = true;
        attemptAtMs_ = nowMs;
        failed_ = !confirmed;
        if (confirmed) {
            failures_ = 0;
            ++writes_;
        } else if (failures_ < UINT8_MAX) {
            ++failures_;
        }
    }

    // Several writes in a row went unanswered: the cap cannot be relied on.
    bool unreliable() const { return failures_ >= 3; }
    uint32_t writes() const { return writes_; }
    uint8_t failures() const { return failures_; }

  private:
    bool attempted_ = false;
    bool failed_ = false;
    uint32_t attemptAtMs_ = 0;
    uint8_t failures_ = 0;
    uint32_t writes_ = 0;
};

// A write's echo that arrives after its exchange gave up is still this
// board's own frame. Without this the bus parser would take it for another
// master and go receive-only until reboot.
class LateEcho {
  public:
    static constexpr uint32_t lifetimeMs = 300;

    void expect(const uint8_t *request, uint32_t nowMs) {
        for (size_t i = 0; i < 4; ++i) header_[i] = request[i];
        expectedAtMs_ = nowMs;
        active_ = true;
        used_ = 0;
    }

    void clear() { active_ = false; }

    // True on the byte that completes a frame with our address, function and
    // register and a valid CRC (`crc16` as AimFrame::crc16).
    template <class Crc>
    bool push(uint8_t byte, uint32_t nowMs, Crc crc16) {
        if (!active_) return false;
        if (nowMs - expectedAtMs_ > lifetimeMs) {
            active_ = false;
            return false;
        }
        if (used_ == sizeof(window_)) {
            for (size_t i = 1; i < sizeof(window_); ++i) window_[i - 1] = window_[i];
            --used_;
        }
        window_[used_++] = byte;
        if (used_ < sizeof(window_)) return false;
        for (size_t i = 0; i < 4; ++i)
            if (window_[i] != header_[i]) return false;
        const uint16_t crc = crc16(window_, 6);
        if (window_[6] != (crc & 0xFF) || window_[7] != (crc >> 8)) return false;
        active_ = false;
        return true;
    }

  private:
    bool active_ = false;
    uint8_t header_[4] = {};
    uint8_t window_[8] = {};
    size_t used_ = 0;
    uint32_t expectedAtMs_ = 0;
};

// Time a trapezoidal move of `distance` takes from rest to rest.
inline float moveSeconds(float distance, float speed, float acceleration) {
    distance = std::fabs(distance);
    if (distance <= 0 || !(speed > 0) || !(acceleration > 0)) return 0;
    const float rampDistance = speed * speed / acceleration;
    if (distance <= rampDistance) return 2.0f * std::sqrt(distance / acceleration);
    return distance / speed + speed / acceleration;
}

// A stroke of `strokeLength` was stopped `remaining` short of its end. How
// long to wait there so the following retraction ends when it would have
// ended anyway: the rest of the way out, plus the return over the whole
// stroke, less the shorter return that is actually left. Any units, as long
// as speed and acceleration match the distances. Bounded, so a bad input
// cannot park the machine.
inline uint32_t holdMilliseconds(float remaining, float strokeLength, float speed, float acceleration,
                                 uint32_t maximumMs = 10000) {
    remaining = std::fabs(remaining);
    strokeLength = std::fabs(strokeLength);
    if (remaining > strokeLength) strokeLength = remaining;
    const float seconds = moveSeconds(remaining, speed, acceleration) +
                          moveSeconds(strokeLength, speed, acceleration) -
                          moveSeconds(strokeLength - remaining, speed, acceleration);
    if (!std::isfinite(seconds) || seconds <= 0) return 0;
    const float ms = seconds * 1000.0f;
    return ms >= static_cast<float>(maximumMs) ? maximumMs : static_cast<uint32_t>(ms);
}

// The drive's own value at boot. `stored` is the value recorded (NVS) the
// last time a cap was about to be lowered, 0 for none. The register lives in
// the drive's RAM, and the drive can stay powered through a restart of this
// board (a reset button, a USB connection, a crash, a short power dip), so a
// lower value that looks like one of this firmware's caps is taken as a cap
// that outlived the restart, and the recorded value stands. Any other value
// is the drive's own.
inline uint16_t originalAtBoot(uint16_t stored, uint16_t observed) {
    const bool storedUsable = stored >= minimumRegister && stored <= maximumRegister + 9;
    // This firmware writes whole percents only (toRegister).
    const bool ours = observed >= minimumRegister && observed % 10 == 0;
    if (storedUsable && stored > observed && ours) return stored;
    return observed;
}

// Everything above, run once per timer tick. The caller supplies positions
// along the extension axis (+ is further out) and applies the result: the cap
// to request, and when the mode that owns the motor has to stop feeding steps.
class Controller {
  public:
    struct Input {
        uint32_t nowMs = 0;
        // The step counter could be read in one fixed frame this tick.
        bool counterValid = false;
        float commandedMm = 0;
        bool extending = false;       // the command is travelling outwards
        // A ramped move is running (not a timed pulse stream, not a brake).
        bool planned = false;
        float plannedSpeedMmS = 0;
        float plannedAccelMmS2 = 0;
        float remainingMm = 0;
        // The newest encoder reading, and how old it was when it arrived.
        bool sampleValid = false;
        uint32_t sequence = 0;
        uint32_t sampledAtMs = 0;
        uint32_t sampleAgeMs = 0;
        float measuredMm = 0;
        float volts = NAN;
        float limitAmps = NAN;        // NAN = Force Limit off
        // No play mode owns the motor: the drive gets its own cap back as
        // soon as the carriage is not held.
        bool resting = false;
        uint16_t original = 0;        // the drive's own cap, 0 = not known
    };

    struct Output {
        uint16_t cap = 0;             // 0 = leave the drive alone
        bool urgent = false;
        bool pressing = false;
        bool retracting = false;
        bool holdYield = false;       // stop feeding steps now and wait
        bool brakeYield = false;      // a timed stream: brake now
        float lagMm = 0;
    };

    static constexpr uint32_t yieldRearmMs = 150;
    static constexpr uint32_t urgentAfterRetractMs = 500;

    explicit Controller(Model model = {}, PressTuning tuning = {})
        : model_(model), tuning_(tuning), press_(tuning) {}

    // The counter changed frame or a new session began: forget the motion.
    void reset() {
        envelope_.reset();
        history_.reset();
        supply_.reset();
        press_.reset();
        retract_.reset();
        haveSample_ = false;
        haveMeasured_ = false;
        haveMeasuredSpeed_ = false;
        holdYielded_ = false;
        brakeYielded_ = false;
        wasRetracting_ = false;
        retractEndedAtMs_ = 0;
        haveRetractEnd_ = false;
    }

    Output tick(const Input &in) {
        Output out;
        if (!in.counterValid) {
            reset();
        } else {
            envelope_.sample(in.commandedMm, in.nowMs);
            history_.add(in.commandedMm, in.nowMs);
            if (in.planned)
                envelope_.plan(plannedPeakMmS(envelope_.speedMmS(), in.plannedSpeedMmS,
                                              in.plannedAccelMmS2, in.remainingMm),
                               in.plannedAccelMmS2, in.nowMs);
            retract_.commanded(envelope_.speedMmS());
            if (in.sampleValid && (!haveSample_ || in.sequence != lastSequence_)) {
                haveSample_ = true;
                lastSequence_ = in.sequence;
                supply_.sample(in.volts, in.nowMs);
                const uint32_t sampledAt = in.sampledAtMs - in.sampleAgeMs;
                float commandedThen = 0;
                if (haveMeasured_ && sampledAt != measuredAtMs_ && history_.at(sampledAt, commandedThen)) {
                    const float seconds = static_cast<float>(sampledAt - measuredAtMs_) / 1000.0f;
                    const float measuredMmS = (in.measuredMm - measuredMm_) / seconds;
                    const float gain = haveMeasuredSpeed_ ? (measuredMmS - measuredMmS_) / seconds : NAN;
                    const float lag = commandedThen - in.measuredMm;
                    press_.sample(in.sequence, lag, envelope_.speedMmS(), measuredMmS, gain);
                    retract_.sample(envelope_.speedMmS(), lag, envelope_.peakSpeedMmS(),
                                    press_.pressing(), measuredMmS, gain, tuning_);
                    haveMeasuredSpeed_ = true;
                    measuredMmS_ = measuredMmS;
                } else {
                    haveMeasuredSpeed_ = false;
                }
                haveMeasured_ = true;
                measuredMm_ = in.measuredMm;
                measuredAtMs_ = sampledAt;
            } else if (!in.sampleValid) {
                // No reading to judge by: neither held nor on the way back.
                press_.reset();
                retract_.reset();
                haveMeasured_ = false;
                haveMeasuredSpeed_ = false;
            }
        }
        const bool pressing = press_.pressing();
        const bool retracting = retract_.retracting();
        if (wasRetracting_ && !retracting) {
            haveRetractEnd_ = true;
            retractEndedAtMs_ = in.nowMs;
        }
        wasRetracting_ = retracting;
        if (haveRetractEnd_ && in.nowMs - retractEndedAtMs_ > urgentAfterRetractMs) haveRetractEnd_ = false;

        if (!pressing) {
            holdYielded_ = false;
            brakeYielded_ = false;
        }
        if (press_.holdDue() && in.extending &&
            (!holdYielded_ || in.nowMs - holdYieldAtMs_ > yieldRearmMs)) {
            if (!holdYielded_) ++holds_;
            holdYielded_ = true;
            holdYieldAtMs_ = in.nowMs;
            out.holdYield = true;
        }
        if (press_.brakeDue() && !brakeYielded_) {
            brakeYielded_ = true;
            out.brakeYield = true;
        }

        out.pressing = pressing;
        out.retracting = retracting;
        out.lagMm = press_.lagMm();
        // With the limit switched off the servo gets its own cap back, but not
        // while the carriage is held: the stored move would go in at full
        // force. The cap then stays until the command has come back to it.
        const bool off = in.resting || !std::isfinite(in.limitAmps) || in.limitAmps <= 0;
        if (in.original != 0 && !(off && pressing)) {
            out.cap = select(model_, off ? NAN : in.limitAmps, in.original, supply_.volts(), retracting);
            // A cap that has to come down because the carriage met something,
            // or because a retraction is over, does not wait for a whole step.
            out.urgent = pressing || haveRetractEnd_;
        }
        return out;
    }

    bool pressing() const { return press_.pressing(); }
    uint32_t presses() const { return press_.presses(); }
    uint32_t holds() const { return holds_; }
    float lagMm() const { return press_.lagMm(); }

  private:
    Model model_;
    PressTuning tuning_;
    Envelope envelope_;
    CommandHistory history_;
    SupplyAverage supply_;
    PressDetector press_;
    RetractDetector retract_;
    bool haveSample_ = false;
    uint32_t lastSequence_ = 0;
    bool haveMeasured_ = false;
    float measuredMm_ = 0;
    uint32_t measuredAtMs_ = 0;
    bool haveMeasuredSpeed_ = false;
    float measuredMmS_ = 0;
    bool holdYielded_ = false;
    bool brakeYielded_ = false;
    uint32_t holdYieldAtMs_ = 0;
    bool wasRetracting_ = false;
    bool haveRetractEnd_ = false;
    uint32_t retractEndedAtMs_ = 0;
    uint32_t holds_ = 0;
};

}  // namespace drive_cap
