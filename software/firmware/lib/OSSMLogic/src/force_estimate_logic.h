#pragma once

// Better force reading: how hard the rod is pushing, from what the 57AIM30
// reports, instead of its supply current alone. Pure logic, no hardware;
// the firmware side is src/services/forceLimit.cpp.
//
// The supply current (register 0x0F) follows electrical power, not push:
// it stays near zero while a carriage pushes slowly and rises with speed
// cubed on a free one (force_limit_logic.h). Two other signals follow the
// push itself:
//
//   Winding current, at any speed. The drive's output duty (0x13, signed,
//   +-100 %) times the supply (0x11) is the voltage on the winding; less the
//   back-EMF (Ke x speed, 0x10) and over the winding resistance it is the
//   winding current, and torque follows that current. All three come from
//   the same telemetry read, so unlike the supply current (which trails the
//   motor by about 40 ms) nothing has to be lined up in time. At speed it
//   is a small difference of two large voltages, so it is noisy there.
//
//   Following error, at low speed. The drive reports how far the carriage
//   trails its target (0x0C/0x0D, encoder counts, measured on the Test Rig as
//   target minus actual). A body in the way makes the carriage trail before
//   the current has risen. How much push one millimetre of error means
//   depends on the loop gains, so it is scaled by the position gain (0x07)
//   and speed gain (0x05) the Stiffness setting has applied. A free carriage
//   also trails, by about 17 ms of travel at the drive's own gains
//   (stiffness_logic.h), and that much is taken off first. With the speed
//   loop's integral active, a steady push is integrated away and the error
//   shrinks during a long hold, so it is a contact signal more than a
//   steady one.
//
// The blend: the winding current always counts; the following error adds
// to it, at full weight below `feFullBelowMmS` and none above
// `feNoneAboveMmS`, by taking the larger of the two. A plain weighted mean
// would halve a steady hold, where the error has been integrated away but
// the current has not.
//
// What free travel takes (friction, a speed-dependent drag, and the mass of
// the carriage and rotor being accelerated) is taken off the winding
// current's push, so a bare carriage reads near zero.
//
// The rest of the firmware works on the supply-current scale that the Force
// Limit, the force gauge and the play screen's trace were measured on
// (Config::Hat::forceLimitMinimumAmps..MaximumAmps, drive_cap::heldAmps).
// The push is put on that scale as the supply current a carriage held still
// at that push would draw: winding current squared times the resistance,
// over the reference supply voltage (power in = I^2 R with no speed). On a
// held carriage the new reading and the old one therefore agree.
//
// NOT MEASURED YET: every number in Constants below is a starting point from
// the datasheet (0.96 N m at 4.4 A, 6.37 mm pulley radius) or a guess, named
// so the bench can replace it. fitOhms() and fitKe() give R and Ke from
// telemetry alone; the bench checklist (docs/force-reading.md) covers the
// rest against a reference force gauge.

#include <cmath>
#include <cstdint>

namespace force_estimate {

enum class Source : uint8_t {
    Blend,   // winding current + following error (this file)
    Supply,  // supply current above free travel (force_limit_logic.h), as before
};

inline const char *sourceName(Source source) { return source == Source::Supply ? "supply" : "blend"; }

struct Constants {
    // Back-EMF, volts per rpm. The datasheet's Kt (0.96 N m / 4.4 A) in SI
    // units gives 0.0228 V/rpm, but free strokes on the R+D bench OSSM
    // (23.2 V, 2026-12-11, R taken as 2.0 and before the duty offset below
    // was taken off) fitted 0.012 to 0.0175, falling with speed. 0.015 is
    // the middle of that until R is fitted against a stop.
    float keVoltsPerRpm = 0.015f;
    // Effective winding resistance, ohms: duty x volts / ohms is the current.
    // Stall test on the R+D bench OSSM (2026-12-11, 23.2 V): duty^2 x V / 0x0F
    // gave 1.79, 1.50 and 1.41 ohms at caps 20, 30 and 40.
    float ohms = 1.5f;
    // Push at the belt per amp of winding current: Kt over the pulley's
    // radius (40 mm per revolution: 6.37 mm), 0.218 / 0.00637.
    float newtonsPerAmp = 34.0f;
    // Push per millimetre of following error at the drive's own gains.
    float feNewtonsPerMm = 20.0f;
    // Free travel, taken off the winding current's push.
    // Fitted on the R+D bench OSSM (2026-12-11, rod free, 977 readings at
    // duty >= 15 %, Kt = newtonsPerAmp assumed): friction -2.6 N (so 0),
    // drag 20.1 N per m/s, mass 0.47 kg (poorly pinned).
    float frictionNewtons = 0.0f;
    float dragNewtonsPerMS = 20.0f;  // per m/s of carriage speed
    float massKg = 0.5f;             // carriage plus rotor inertia at the belt
    // The following error's weight by carriage speed.
    float feFullBelowMmS = 20.0f;
    float feNoneAboveMmS = 80.0f;
    // A following error older than this does not count. The telemetry poll
    // is 20 ms; on the R+D bench OSSM (2026-12-11) a 9 mm error read 116 ms
    // earlier at speed was still counted after the carriage slowed down
    // (182 N, rod free).
    uint32_t feMaxAgeMs = 60;
    // A carriage gaining speed towards its target faster than this is
    // catching up (a turn-round, or a motor at the end of its supply), not
    // held: its following error does not count, for feCatchUpHoldMs after
    // too. Same threshold as the Force Limit's hold detection
    // (drive_cap::PressTuning::catchingUpMmS2). On the R+D bench OSSM
    // (2026-12-11) the following error read 200 to 380 N at turn-rounds with
    // nothing on the rod: the carriage passes through low speed there while
    // still trailing the command that has already turned.
    float feCatchUpMmS2 = 5000.0f;
    uint32_t feCatchUpHoldMs = 60;
    // A free carriage trails by this much travel at the drive's own gains.
    float stockLagSeconds = 0.017f;
    // ...and, while it gains speed towards its target, this much more per
    // mm/s^2 (mm per mm/s^2, i.e. s^2). Bench OSSM (2026-12-11), rod free:
    // 0.54 to 0.83 mm past the speed lag at 1000 to 3400 mm/s^2 leaving a
    // turn-round, below the catch-up threshold.
    float accelLagSeconds2 = 0.00025f;
    // Readings outside this are not believed (clipped).
    float maxWindingAmps = 12.0f;
    // The power-balance signal (balanceAmps) is worked out only above this
    // duty: below it the division by the duty runs away.
    float balanceMinDutyPercent = 5.0f;
    // At or above this duty the power-balance winding current (0x0F over the
    // duty share) is the winding current the estimate uses; below it the
    // R/Ke model. Stall test (bench, 2026-12-11): 0x0F is the supply current
    // (x5.0 from cap 20 to 40) and 0x0F / duty is linear in the cap (2.5,
    // 4.5, 6.3 A), with the power balancing against duty^2 V / R. At cap 10
    // (duty 9.8 %) it read 0.41 A, inside the drive's dead band.
    float balanceTrustDutyPercent = 15.0f;
    // At or above this motor speed the power balance is used at any duty
    // (dividing by at least balanceMinDutyPercent): the R/Ke model's error
    // grows with speed (Ke fits fell from 0.018 to 0.012 between speeds 20
    // and 100) and gave the whole free-travel p95 on the bench rerun (110 N
    // below 15 % duty against 9.7 N from the balance). Near standstill the
    // model stays: there it has no Ke term, and the balance under-reads in
    // the dead band.
    float balanceMovingRpm = 60.0f;
    // 0x0F's floor: it reads 0.004 A with the motor doing nothing. At or
    // under supplyQuietAmps the winding current is near zero whatever the
    // model says (bench rerun on 4a60e5f: slow rows at 6-52 rpm, duty 2.9 to
    // 7.4 %, 0x0F at its floor, where the model read 0.8-1.3 A because the
    // rest duty offset does not hold for a positive duty). The balance, with
    // the floor taken off 0x0F, is used there too.
    float supplyFloorAmps = 0.004f;
    float supplyQuietAmps = 0.010f;
    // The supply voltage the Force Limit's scale was measured at
    // (drive_cap::Model::referenceVolts).
    float referenceVolts = 19.2f;
    // Encoder counts per millimetre of travel: 32768 per revolution over
    // 40 mm.
    float countsPerMm = 819.2f;
    float mmPerRevolution = 40.0f;
};

struct Input {
    // 0x13, signed, -100..100, less what it reads at rest (DutyOffset).
    float dutyPercent = NAN;
    float volts = NAN;        // 0x11
    float speedRpm = NAN;     // 0x10, signed
    float supplyAmps = NAN;   // 0x0F, for the power-balance signal only
    float accelMmS2 = 0;      // the carriage's, from successive speeds (AccelFilter)
    // CatchUp::excused(): the following error is lag being made up.
    bool catchingUp = false;
    bool haveFollowingError = false;
    int32_t followingErrorCounts = 0;  // 0x0C/0x0D
    uint32_t followingErrorAgeMs = UINT32_MAX;
    // The carriage speed read with the following error (unsigned, mm/s). An
    // error read at or above feNoneAboveMmS is lag at speed, not push, and
    // does not count once the carriage has slowed. NAN = not known.
    float followingErrorSpeedMmS = NAN;
    // The gains in the drive now, as shares of its own (Stiffness).
    float positionShare = 1;  // 0x07
    float speedShare = 1;     // 0x05
};

struct Estimate {
    bool valid = false;        // duty, supply and speed were all usable
    bool clipped = false;      // the winding current was out of range
    bool fromBalance = false;  // windingAmps is the power balance, not the model
    float speedMmS = 0;        // carriage speed, unsigned
    float windingAmps = 0;     // signed
    float currentNewtons = 0;  // from the winding current, before free travel
    float freeNewtons = 0;     // what free travel takes
    float feMm = 0;            // following error beyond the free lag, unsigned
    float feNewtons = 0;
    float feWeight = 0;
    float pushNewtons = 0;     // the reading
    float heldAmps = 0;        // ...on the Force Limit's supply-current scale
    // The winding current from measured values alone (0x0F over the duty
    // share): windingAmps at or above balanceTrustDutyPercent. NAN below
    // balanceMinDutyPercent or without a supply reading.
    float balanceAmps = NAN;
    float balanceNewtons = NAN;
};

// Winding current from the power balance: the supply delivers supply volts
// x supply amps, the winding takes duty x supply volts x winding amps, so
// with small losses the winding current is supply amps / duty. Measured
// values only (no R, no Ke), but 0x0F trails the motor by about 40 ms and is
// filtered by the drive, and the division runs away near zero duty: NAN
// below `minDutyPercent`. Signed like the duty.
inline float balanceAmps(float dutyPercent, float supplyAmps, float minDutyPercent) {
    if (!std::isfinite(dutyPercent) || !std::isfinite(supplyAmps) || std::fabs(dutyPercent) < minDutyPercent ||
        !(minDutyPercent > 0))
        return NAN;
    return std::fabs(supplyAmps) / (dutyPercent / 100.0f);
}

inline bool usableVolts(float volts) { return std::isfinite(volts) && volts >= 12.0f && volts <= 60.0f; }

inline float clampShare(float share) {
    if (!std::isfinite(share) || share <= 0) return 1.0f;
    return share > 1 ? 1.0f : share;
}

// The following error's weight at a carriage speed: 1 at or below
// feFullBelowMmS, 0 at or above feNoneAboveMmS, straight between.
inline float feWeight(const Constants &c, float speedMmS) {
    const float speed = std::fabs(speedMmS);
    if (!std::isfinite(speed)) return 0;
    if (speed <= c.feFullBelowMmS) return 1;
    if (speed >= c.feNoneAboveMmS || c.feNoneAboveMmS <= c.feFullBelowMmS) return 0;
    return (c.feNoneAboveMmS - speed) / (c.feNoneAboveMmS - c.feFullBelowMmS);
}

// Winding current, signed: (duty x supply - Ke x speed) / R.
inline float windingAmps(const Constants &c, float dutyPercent, float volts, float speedRpm) {
    if (!std::isfinite(dutyPercent) || !usableVolts(volts) || !std::isfinite(speedRpm) || !(c.ohms > 0))
        return NAN;
    return (dutyPercent / 100.0f * volts - c.keVoltsPerRpm * speedRpm) / c.ohms;
}

// The supply current a carriage held still at this push would draw: the
// Force Limit's scale.
inline float heldAmpsOfNewtons(const Constants &c, float newtons) {
    if (!std::isfinite(newtons) || newtons <= 0 || !(c.newtonsPerAmp > 0) || !(c.referenceVolts > 0)) return 0;
    const float amps = newtons / c.newtonsPerAmp;
    return amps * amps * c.ohms / c.referenceVolts;
}

// The other way round: the push of a held carriage drawing this supply
// current. For readouts that show the Force Limit's line in newtons.
inline float newtonsOfHeldAmps(const Constants &c, float amps) {
    if (!std::isfinite(amps) || amps <= 0 || !(c.ohms > 0)) return 0;
    return std::sqrt(amps * c.referenceVolts / c.ohms) * c.newtonsPerAmp;
}

inline Estimate estimate(const Constants &c, const Input &in) {
    Estimate out;
    const float winding = windingAmps(c, in.dutyPercent, in.volts, in.speedRpm);
    if (!std::isfinite(winding)) return out;
    out.valid = true;
    out.speedMmS = std::fabs(in.speedRpm) / 60.0f * c.mmPerRevolution;
    out.windingAmps = winding;
    out.balanceAmps = balanceAmps(in.dutyPercent, in.supplyAmps, c.balanceMinDutyPercent);
    if (std::isfinite(out.balanceAmps)) out.balanceNewtons = std::fabs(out.balanceAmps) * c.newtonsPerAmp;
    const bool haveSupply = std::isfinite(in.supplyAmps) && c.balanceMinDutyPercent > 0;
    const bool moving = haveSupply && std::fabs(in.speedRpm) >= c.balanceMovingRpm;
    const bool quiet = haveSupply && std::fabs(in.supplyAmps) <= c.supplyQuietAmps;
    if (moving || quiet ||
        (std::isfinite(out.balanceAmps) && std::fabs(in.dutyPercent) >= c.balanceTrustDutyPercent)) {
        // Measured, not modelled: signed like the duty.
        const float share = std::fmax(std::fabs(in.dutyPercent), c.balanceMinDutyPercent) / 100.0f;
        const float amps = std::fmax(0.0f, std::fabs(in.supplyAmps) - c.supplyFloorAmps) / share;
        out.windingAmps = in.dutyPercent < 0 ? -amps : amps;
        out.fromBalance = true;
    }
    if (std::fabs(out.windingAmps) > c.maxWindingAmps) {
        out.clipped = true;
        out.windingAmps = out.windingAmps > 0 ? c.maxWindingAmps : -c.maxWindingAmps;
    }
    out.currentNewtons = std::fabs(out.windingAmps) * c.newtonsPerAmp;
    const float accel = std::isfinite(in.accelMmS2) ? std::fabs(in.accelMmS2) : 0.0f;
    out.freeNewtons = c.frictionNewtons + c.dragNewtonsPerMS * out.speedMmS / 1000.0f +
                      c.massKg * accel / 1000.0f;
    float push = out.currentNewtons - out.freeNewtons;
    if (push < 0) push = 0;

    out.feWeight = in.catchingUp ? 0.0f : feWeight(c, out.speedMmS);
    const bool readSlow = !std::isfinite(in.followingErrorSpeedMmS) ||
                          std::fabs(in.followingErrorSpeedMmS) < c.feNoneAboveMmS;
    if (in.haveFollowingError && in.followingErrorAgeMs <= c.feMaxAgeMs && readSlow && out.feWeight > 0 &&
        c.countsPerMm > 0) {
        const float position = clampShare(in.positionShare);
        const float speed = clampShare(in.speedShare);
        // A softer position gain makes a free carriage trail further.
        // Gaining speed towards the target (acceleration along the error)
        // adds lag too; slowing against it (a body in the way) adds none.
        float gaining = 0;
        if (std::isfinite(in.accelMmS2) && in.followingErrorCounts != 0)
            gaining = in.followingErrorCounts > 0 ? in.accelMmS2 : -in.accelMmS2;
        if (gaining < 0) gaining = 0;
        const float freeLagMm = (out.speedMmS * c.stockLagSeconds + gaining * c.accelLagSeconds2) / position;
        float mm = std::fabs(static_cast<float>(in.followingErrorCounts)) / c.countsPerMm - freeLagMm;
        if (mm < 0) mm = 0;
        out.feMm = mm;
        out.feNewtons = c.feNewtonsPerMm * mm * position * speed;
        const float weighted = out.feWeight * out.feNewtons;
        if (weighted > push) push = weighted;
    } else {
        out.feWeight = 0;
    }
    out.pushNewtons = push;
    out.heldAmps = heldAmpsOfNewtons(c, push);
    return out;
}

// The carriage's acceleration from successive speed readings, smoothed over
// a few readings. A gap longer than maxGapMs starts again.
class AccelFilter {
  public:
    explicit AccelFilter(float smoothing = 0.5f, uint32_t maxGapMs = 100)
        : smoothing_(smoothing), maxGapMs_(maxGapMs) {}

    void reset() {
        have_ = false;
        accel_ = 0;
    }

    float update(float speedMmS, uint32_t nowMs) {
        if (!std::isfinite(speedMmS)) return accel_;
        if (have_) {
            const uint32_t elapsed = nowMs - atMs_;
            if (elapsed == 0) return accel_;
            if (elapsed > maxGapMs_) {
                accel_ = 0;
            } else {
                const float raw = (speedMmS - speed_) * 1000.0f / elapsed;
                accel_ += smoothing_ * (raw - accel_);
            }
        }
        have_ = true;
        speed_ = speedMmS;
        atMs_ = nowMs;
        return accel_;
    }

    float mmS2() const { return accel_; }

  private:
    float smoothing_;
    uint32_t maxGapMs_;
    bool have_ = false;
    float speed_ = 0;
    float accel_ = 0;
    uint32_t atMs_ = 0;
};

// Whether the carriage is catching up with its target: accelerating along
// the following error (towards the target) faster than feCatchUpMmS2, now
// or within feCatchUpHoldMs. A carriage held by a body cannot gain speed
// towards its target; one turning round or trailing a fast command does.
// `accelMmS2` and the error must be signed in the same frame (both follow
// the motor shaft: 0x10 and 0x0C/0x0D).
class CatchUp {
  public:
    void reset() { have_ = false; }

    bool update(const Constants &c, float accelMmS2, int32_t followingErrorCounts, uint32_t nowMs) {
        if (std::isfinite(accelMmS2) && followingErrorCounts != 0) {
            const float towards = followingErrorCounts > 0 ? accelMmS2 : -accelMmS2;
            if (towards > c.feCatchUpMmS2) {
                have_ = true;
                atMs_ = nowMs;
            }
        }
        return excused(c, nowMs);
    }

    bool excused(const Constants &c, uint32_t nowMs) const {
        return have_ && nowMs - atMs_ <= c.feCatchUpHoldMs;
    }

  private:
    bool have_ = false;
    uint32_t atMs_ = 0;
};

// The duty the drive reports with nothing to push. Measured on the R+D
// bench OSSM (2026-12-11): 0x13 read -4.13 % at rest with the speed at 0
// and 0.004 A of supply current, which by duty x volts / R is half an amp
// and 16 N of push that is not there. The offset is learned while the
// carriage stands still and the supply current says nothing is being
// pushed, and taken off every reading. Whether it holds while moving is
// for the bench (a Ke that fits the same at every speed says it does).
class DutyOffset {
  public:
    static constexpr float stillRpm = 0.5f;
    static constexpr float idleAmps = 0.02f;   // supply current of a carriage pushing nothing
    static constexpr float largestPercent = 10.0f;

    explicit DutyOffset(float smoothing = 0.1f) : smoothing_(smoothing) {}

    void reset() {
        have_ = false;
        offset_ = 0;
    }

    void update(float dutyPercent, float speedRpm, float supplyAmps) {
        if (!std::isfinite(dutyPercent) || !std::isfinite(speedRpm) || !std::isfinite(supplyAmps)) return;
        if (std::fabs(speedRpm) > stillRpm || std::fabs(supplyAmps) > idleAmps) return;
        if (std::fabs(dutyPercent) > largestPercent) return;
        if (!have_) {
            have_ = true;
            offset_ = dutyPercent;
        } else {
            offset_ += smoothing_ * (dutyPercent - offset_);
        }
    }

    bool learned() const { return have_; }
    // 0 until learned.
    float percent() const { return offset_; }

  private:
    float smoothing_;
    bool have_ = false;
    float offset_ = 0;
};

// Calibration from telemetry alone (no gauge needed). Pass the duty with
// the offset taken off.
//
// Held still, the winding takes all the power: supply current x supply
// voltage = duty x supply voltage x winding current, and the winding current
// is duty x supply voltage / R. So R = duty^2 x supply voltage / supply
// current. Needs a carriage pressing on something with a real push (a
// supply current of at least minAmps). NAN when the sample does not qualify.
inline float fitOhms(float dutyPercent, float volts, float supplyAmps, float speedRpm,
                     float minAmps = 0.2f, float maxStillRpm = 2.0f) {
    if (!std::isfinite(dutyPercent) || !usableVolts(volts) || !std::isfinite(supplyAmps) ||
        !std::isfinite(speedRpm) || supplyAmps < minAmps || std::fabs(speedRpm) > maxStillRpm)
        return NAN;
    const float duty = dutyPercent / 100.0f;
    if (std::fabs(duty) < 0.01f) return NAN;
    return duty * duty * volts / supplyAmps;
}

// At a steady speed the winding current is supply current / duty (the same
// power balance), so Ke = (duty x supply - R x winding current) / speed.
// Needs a known R and a carriage turning at least minRpm. NAN otherwise.
inline float fitKe(float dutyPercent, float volts, float supplyAmps, float speedRpm, float ohms,
                   float minRpm = 100.0f) {
    if (!std::isfinite(dutyPercent) || !usableVolts(volts) || !std::isfinite(supplyAmps) ||
        !std::isfinite(speedRpm) || !(ohms > 0) || std::fabs(speedRpm) < minRpm)
        return NAN;
    const float duty = dutyPercent / 100.0f;
    if (std::fabs(duty) < 0.01f) return NAN;
    const float winding = std::copysign(std::fabs(supplyAmps / duty), duty);
    return (duty * volts - ohms * winding) / speedRpm;
}

}  // namespace force_estimate
