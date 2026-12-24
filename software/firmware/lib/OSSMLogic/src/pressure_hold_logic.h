#pragma once

#include <cmath>
#include <cstdint>

// Constant-pressure hold and grind: pure logic, no hardware
// (src/ossm/pressure_hold/pressure_hold.cpp runs it; docs/pressure-hold.md
// has the procedure).
//
// The mode, on a 57AIM30 with an OSSM HAT that owns the bus in STEP/DIR:
//
//   Approach  The carriage moves out slowly with the servo's output cap
//             (register 0x18) low, until it meets a body: it falls behind
//             its command (the Force Limit's hold detection, or a lag over
//             a threshold) or the force reading rises over a threshold.
//   Press     The target goes a set distance past the contact point and the
//             cap is set to the pressure the knob asks for. The servo cannot
//             reach the target, so it presses with what the cap allows: the
//             pressure is the cap, not the distance.
//   Hold      The cap stays at the pressure (Steady), or is modulated over
//             time: Pulse (a soft-edged square) or Wave (a slow sine, the
//             "grind"). The drive halves its output after 3 s of stall (0x18
//             units digit 0); the stall keeper moves the carriage a little
//             before then: it writes the same cap again (Rewrite, the
//             default), backs the carriage off briefly (Relief) or keeps the
//             target moving (Dither). The bench picks one (test 4).
//   Retract   Back to the contact point less a margin, with the cap still
//             low: the knob at zero, a release from the remote, lost
//             telemetry, or the drive guard. A Stop (long press, emergency
//             stop, leaving the mode) cuts the servo's output instead, as it
//             does in every mode.
//
// Every number below is a named constant that has not been measured on a
// machine yet; the bench checklist measures them (docs/pressure-hold.md).
namespace pressure_hold {

struct Config {
    // Approach: slow, and with the cap low enough that meeting a body is
    // gentle. The Force Limit's running floor (drive_cap::slowFloor) is 8 %
    // at rest and about 10 % at 15 mm/s. On the bench 12 % fell 6 mm behind
    // in free travel over 3 s (it clamps the output), so 20 %.
    float approachMmS = 15.0f;
    float approachMmS2 = 300.0f;
    float approachCapPercent = 20.0f;  // at the reference supply (19.2 V)
    // Contact: a carriage this far behind its command, beyond what free
    // travel trails by (drive_cap::PressTuning: 1.5 mm plus 30 ms of travel,
    // times the Stiffness lag scale), or a force reading this high on the
    // Force Limit's 0-100 scale, for this many readings in a row. Readings in
    // the first moments of the approach are ignored (the ramp up).
    float contactLagMm = 1.5f;
    float lagSecondsOfSpeed = 0.03f;
    float contactForcePercent = 40.0f;
    uint8_t contactReadings = 3;
    uint32_t ignoreFirstMs = 300;
    // Lag alone is no contact: a carriage that trails its command but still
    // moves (a weak cap, friction) has met nothing. Lag counts only while
    // the drive's own speed reading is under this share of the approach
    // speed, i.e. the carriage has stopped.
    float contactStallShare = 0.4f;
    // A hold that reaches its target with no lag and no force pressed on
    // nothing (a false contact): after this long the approach goes on from
    // there, at most `maxResumes` times an approach.
    float freeHoldLagMm = 0.3f;
    float freeHoldForcePercent = 5.0f;
    uint32_t freeHoldMs = 1500;
    uint8_t maxResumes = 3;
    // The knob must move this far before the pressure follows it, so a knob
    // reading that jitters does not flip the cap between two registers.
    float knobHysteresisPercent = 2.0f;
    // Press: how far the target goes past the contact point (the Past
    // control, 0-100, maps onto 0 to this) and how fast it goes there.
    float maxPastContactMm = 20.0f;
    float pressMmS = 10.0f;
    float pressMmS2 = 300.0f;
    // Pressure (the knob, 1-100) onto the cap at the reference supply: from
    // just over what presses at all (6.3 %, drive_cap::Model) to the top.
    // A held carriage draws about (0.0468 x (cap - 6.3))^2 A: 8 % ≈ 0.01 A,
    // 20 % ≈ 0.41 A, 30 % ≈ 1.23 A. Never above the drive's own cap.
    float pressFloorPercent = 8.0f;
    float pressTopPercent = 30.0f;
    float knobDeadZonePercent = 2.0f;
    // Modulation (the Motion control: 50 steady, below it Pulse, above it
    // Wave; farther from 50 is faster). Swing (0-100) is how far the cap
    // dips, as a share of the pressure above the floor.
    float pulseMinHz = 0.25f;
    float pulseMaxHz = 2.0f;
    float waveMinHz = 0.1f;
    float waveMaxHz = 1.0f;
    float pulseEdgeShare = 0.2f;  // of a period, for each soft edge
    float steadyBand = 5.0f;      // Motion within 50 +/- this is steady
    // The cap is put at most this often while it is modulated: each change
    // is a write on the RS-485 bus between two telemetry reads.
    uint32_t capUpdateMs = 100;
    // The stall keeper. The drive halves its output after 3 s of stall: it
    // rewrites 0x18 to half by itself (560 -> 280 seen on Test Rig Thailand,
    // 2026-12-11) and gives the output back when the cap is written or the
    // carriage moves. Rewrite (the default) writes the same cap again before
    // the 3 s are up, with no motion; Relief backs the carriage off briefly;
    // Dither swings the target. None leaves it, to measure the halving.
    uint32_t stallMs = 3000;
    uint32_t rewriteEveryMs = 2400;
    uint32_t reliefEveryMs = 2400;  // Relief: back off this often...
    uint32_t reliefForMs = 250;     // ...for this long...
    float reliefMm = 1.0f;          // ...to this far behind the contact point
    float reliefMmS = 60.0f;
    float reliefMmS2 = 3000.0f;
    float ditherMm = 0.8f;          // Dither: the target swings +/- this
    float ditherHz = 1.0f;
    // Retract: to the contact point less this, at this speed.
    float backOffMm = 8.0f;
    float retractMmS = 30.0f;
    float retractMmS2 = 500.0f;
    // Lost telemetry: no new reading for this long.
    uint32_t staleMs = 300;
    // Ends of travel: the carriage never goes closer than this to either.
    float keepoutMm = 6.0f;
};

enum class Phase : uint8_t {
    Waiting,     // the knob is at zero: retracted, nothing pressed
    Approach,    // moving out to find contact
    Pressing,    // contact found, the target goes past it
    Holding,     // pressing at the cap, modulated
    Retracting,  // backing off to the contact point less the margin
    Released,    // retracted by the remote; a release again approaches
    NoContact,   // the approach reached the end of travel without contact
    Unavailable, // this machine cannot do it (no HAT owning the bus)
};

inline const char *phaseName(Phase phase) {
    switch (phase) {
        case Phase::Waiting: return "waiting";
        case Phase::Approach: return "approach";
        case Phase::Pressing: return "pressing";
        case Phase::Holding: return "holding";
        case Phase::Retracting: return "retracting";
        case Phase::Released: return "released";
        case Phase::NoContact: return "noContact";
        case Phase::Unavailable: return "unavailable";
    }
    return "?";
}

// Why the last retraction happened.
enum class Retract : uint8_t { None, KnobZero, Release, Telemetry, Guard, NoContact, Stop };

inline const char *retractName(Retract reason) {
    switch (reason) {
        case Retract::None: return "none";
        case Retract::KnobZero: return "knobZero";
        case Retract::Release: return "release";
        case Retract::Telemetry: return "telemetry";
        case Retract::Guard: return "guard";
        case Retract::NoContact: return "noContact";
        case Retract::Stop: return "stop";
    }
    return "?";
}

enum class Motion : uint8_t { Steady, Pulse, Wave };

inline const char *motionName(Motion motion) {
    switch (motion) {
        case Motion::Steady: return "steady";
        case Motion::Pulse: return "pulse";
        case Motion::Wave: return "wave";
    }
    return "?";
}

enum class StallKeeper : uint8_t { Rewrite, Relief, Dither, None };

inline const char *stallKeeperName(StallKeeper keeper) {
    switch (keeper) {
        case StallKeeper::Rewrite: return "rewrite";
        case StallKeeper::Relief: return "relief";
        case StallKeeper::Dither: return "dither";
        case StallKeeper::None: return "none";
    }
    return "?";
}

inline float clampf(float value, float low, float high) {
    if (!std::isfinite(value)) return low;
    return value < low ? low : value > high ? high : value;
}

// ── Controls ────────────────────────────────────────────────────────────

// The Past control (0-100) in millimetres past the contact point.
inline float pastContactMm(float percent, const Config &config = {}) {
    return clampf(percent, 0, 100) / 100.0f * config.maxPastContactMm;
}

struct MotionChoice {
    Motion motion = Motion::Steady;
    float hz = 0;
};

// The Motion control (0-100): 50 (within the steady band) holds steady;
// below it pulses, above it waves, faster the farther from 50.
inline MotionChoice motionFor(float percent, const Config &config = {}) {
    const float value = clampf(percent, 0, 100);
    MotionChoice out;
    const float low = 50.0f - config.steadyBand;
    const float high = 50.0f + config.steadyBand;
    if (value < low) {
        out.motion = Motion::Pulse;
        const float share = low > 0 ? (low - value) / low : 1.0f;
        out.hz = config.pulseMinHz + (config.pulseMaxHz - config.pulseMinHz) * share;
    } else if (value > high) {
        out.motion = Motion::Wave;
        const float span = 100.0f - high;
        const float share = span > 0 ? (value - high) / span : 1.0f;
        out.hz = config.waveMinHz + (config.waveMaxHz - config.waveMinHz) * share;
    }
    return out;
}

// True while the knob asks for no pressure: the mode retracts and waits.
inline bool knobAtZero(float pressurePercent, const Config &config = {}) {
    return !std::isfinite(pressurePercent) || pressurePercent < config.knobDeadZonePercent;
}

// The cap (percent at the reference supply) a pressure asks for: the floor
// at the knob's first step, the top at 100. The thermal guard's share
// (forceLimit::guardPercent, 100 = no limit) scales the part above the
// floor. NAN when the knob is at zero.
inline float pressureCapPercent(float pressurePercent, int guardPercent = 100, const Config &config = {}) {
    if (knobAtZero(pressurePercent, config)) return NAN;
    const float share = clampf(pressurePercent, 0, 100) / 100.0f;
    const float guard = clampf(static_cast<float>(guardPercent), 0, 100) / 100.0f;
    return config.pressFloorPercent + (config.pressTopPercent - config.pressFloorPercent) * share * guard;
}

// ── Modulation ──────────────────────────────────────────────────────────

// The shape of the modulation at `elapsedMs` into the hold: 1 at the top,
// 0 at the bottom. Steady is always 1. Pulse is a square wave whose edges
// are half a cosine wide, so the cap never jumps; Wave is a cosine that
// starts at the top.
inline float shapeAt(Motion motion, float hz, uint32_t elapsedMs, const Config &config = {}) {
    if (motion == Motion::Steady || !(hz > 0)) return 1.0f;
    const double cycles = static_cast<double>(elapsedMs) / 1000.0 * hz;
    const float phase = static_cast<float>(cycles - std::floor(cycles));  // 0..1
    constexpr float pi = 3.14159265f;
    if (motion == Motion::Wave) return 0.5f * (1.0f + std::cos(2.0f * pi * phase));
    // Pulse: top for half a period, bottom for the other half. Each edge is
    // `pulseEdgeShare` of a period wide, centred on 0.5 (falling) and on
    // 0 / 1 (rising), and shaped as half a cosine.
    const float edge = clampf(config.pulseEdgeShare, 0.01f, 0.5f);
    const float half = edge / 2.0f;
    auto rise = [&](float x) { return 0.5f * (1.0f - std::cos(pi * clampf(x, 0, 1))); };
    if (phase < half) return rise((phase + half) / edge);
    if (phase <= 0.5f - half) return 1.0f;
    if (phase < 0.5f + half) return 1.0f - rise((phase - (0.5f - half)) / edge);
    if (phase <= 1.0f - half) return 0.0f;
    return rise((phase - (1.0f - half)) / edge);
}

// The cap (reference percent) at a moment of the hold: the pressure's cap,
// dipping by `swingPercent` of what it has above the press floor as the
// shape goes from 1 to 0.
inline float modulatedCapPercent(float pressureCap, float swingPercent, float shape, const Config &config = {}) {
    if (!std::isfinite(pressureCap)) return NAN;
    const float above = pressureCap - config.pressFloorPercent;
    if (above <= 0) return pressureCap;
    const float swing = clampf(swingPercent, 0, 100) / 100.0f;
    return pressureCap - above * swing * (1.0f - clampf(shape, 0, 1));
}

// Puts the cap at most every capUpdateMs while it moves, and at once when it
// has to come down by a whole percent or more (the knob turned down, a
// retraction): each change is a write on the RS-485 bus.
class CapPacer {
  public:
    void reset() { have_ = false; }
    // The cap to request now, given the one wanted; whole percents.
    float next(float wanted, uint32_t nowMs, const Config &config = {}) {
        if (!std::isfinite(wanted)) {
            have_ = false;
            return NAN;
        }
        const float rounded = std::floor(wanted + 0.5f);
        if (!have_ || rounded <= sent_ - 1.0f || nowMs - sentAtMs_ >= config.capUpdateMs) {
            if (!have_ || rounded != sent_) {
                sent_ = rounded;
                sentAtMs_ = nowMs;
            }
            have_ = true;
        }
        return sent_;
    }

  private:
    bool have_ = false;
    float sent_ = 0;
    uint32_t sentAtMs_ = 0;
};

// ── Contact ─────────────────────────────────────────────────────────────

struct ContactReading {
    uint32_t sequence = 0;     // telemetry reading it came from
    uint32_t nowMs = 0;
    float lagMm = NAN;         // commanded minus measured, along the extension
    float speedMmS = 0;        // commanded speed
    float lagScale = 1;        // Stiffness: free lag times this
    bool held = false;         // the Force Limit's hold detection says held
    float forcePercent = NAN;  // force reading on the Force Limit's scale
    float measuredSpeedMmS = NAN;  // the drive's own speed reading (NAN = none)
};

enum class ContactCause : uint8_t { None, Held, Lag, Force };

inline const char *contactCauseName(ContactCause cause) {
    switch (cause) {
        case ContactCause::None: return "none";
        case ContactCause::Held: return "held";
        case ContactCause::Lag: return "lag";
        case ContactCause::Force: return "force";
    }
    return "?";
}

class ContactDetector {
  public:
    void start(uint32_t nowMs) {
        startedAtMs_ = nowMs;
        count_ = 0;
        lastSequence_ = 0;
        haveSequence_ = false;
        cause_ = ContactCause::None;
    }

    // One reading; true once `contactReadings` new readings in a row show
    // contact.
    bool sample(const ContactReading &in, const Config &config = {}) {
        if (static_cast<int32_t>(in.nowMs - startedAtMs_) < static_cast<int32_t>(config.ignoreFirstMs)) return false;
        if (haveSequence_ && in.sequence == lastSequence_) return count_ >= config.contactReadings;
        haveSequence_ = true;
        lastSequence_ = in.sequence;
        const float scale = std::isfinite(in.lagScale) && in.lagScale > 1 ? in.lagScale : 1.0f;
        const float allowance = (config.contactLagMm + config.lagSecondsOfSpeed * std::fabs(in.speedMmS)) * scale;
        ContactCause cause = ContactCause::None;
        if (in.held) cause = ContactCause::Held;
        else if (std::isfinite(in.lagMm) && in.lagMm > allowance && std::isfinite(in.measuredSpeedMmS) &&
                 std::fabs(in.measuredSpeedMmS) < config.contactStallShare * std::fabs(in.speedMmS))
            cause = ContactCause::Lag;
        else if (std::isfinite(in.forcePercent) && in.forcePercent >= config.contactForcePercent)
            cause = ContactCause::Force;
        if (cause == ContactCause::None) {
            count_ = 0;
            return false;
        }
        if (count_ < 255) ++count_;
        if (count_ == 1 || cause_ == ContactCause::None) cause_ = cause;
        return count_ >= config.contactReadings;
    }

    ContactCause cause() const { return count_ > 0 ? cause_ : ContactCause::None; }
    // The allowance a free carriage is given at `speedMmS` (for the log).
    static float allowanceMm(float speedMmS, float lagScale, const Config &config = {}) {
        const float scale = std::isfinite(lagScale) && lagScale > 1 ? lagScale : 1.0f;
        return (config.contactLagMm + config.lagSecondsOfSpeed * std::fabs(speedMmS)) * scale;
    }

  private:
    uint32_t startedAtMs_ = 0;
    uint32_t lastSequence_ = 0;
    bool haveSequence_ = false;
    uint8_t count_ = 0;
    ContactCause cause_ = ContactCause::None;
};

// A hold with nothing to press on: at its target, no lag, no force.
inline bool holdLooksFree(float lagMm, float forcePercent, const Config &config = {}) {
    return std::isfinite(lagMm) && std::fabs(lagMm) < config.freeHoldLagMm && std::isfinite(forcePercent) &&
           forcePercent < config.freeHoldForcePercent;
}

// The knob with hysteresis: follows a move of at least
// knobHysteresisPercent, and always follows to zero (and to 100).
class SteadyKnob {
  public:
    void reset() { have_ = false; }
    float update(float raw, const Config &config = {}) {
        if (!std::isfinite(raw)) return raw;
        if (!have_ || std::fabs(raw - value_) >= config.knobHysteresisPercent ||
            raw <= config.knobDeadZonePercent || raw >= 100.0f) {
            value_ = raw;
            have_ = true;
        }
        return value_;
    }

  private:
    float value_ = 0;
    bool have_ = false;
};

// ── Targets ─────────────────────────────────────────────────────────────

// Millimetres out from home (positive outwards), clamped to the travel the
// keepout leaves.
inline float clampDepth(float depthMm, float strokeMm, const Config &config = {}) {
    const float low = config.keepoutMm;
    const float high = strokeMm - config.keepoutMm;
    if (!(high > low)) return low;
    return clampf(depthMm, low, high);
}

// Where the hold aims: past the contact point by the Past control.
inline float holdTargetMm(float contactMm, float pastMm, float strokeMm, const Config &config = {}) {
    return clampDepth(contactMm + clampf(pastMm, 0, config.maxPastContactMm), strokeMm, config);
}

// Where a retraction goes: the contact point less the margin.
inline float retractTargetMm(float contactMm, float strokeMm, const Config &config = {}) {
    return clampDepth(contactMm - config.backOffMm, strokeMm, config);
}

// The stall keeper's target at `elapsedMs` into the hold, and whether the
// carriage is backed off for a relief now. The drive halves its output after
// 3 s of stall and gives it back once the carriage moves.
struct KeeperTarget {
    float depthMm = 0;
    bool relief = false;
};

inline KeeperTarget keeperTarget(StallKeeper keeper, uint32_t elapsedMs, float contactMm, float holdMm,
                                 float strokeMm, const Config &config = {}) {
    KeeperTarget out;
    out.depthMm = holdMm;
    if (keeper == StallKeeper::Relief && config.reliefEveryMs > 0) {
        const uint32_t into = elapsedMs % (config.reliefEveryMs + config.reliefForMs);
        if (elapsedMs >= config.reliefEveryMs && into >= config.reliefEveryMs) {
            out.relief = true;
            out.depthMm = clampDepth(contactMm - config.reliefMm, strokeMm, config);
        }
    } else if (keeper == StallKeeper::Dither && config.ditherHz > 0) {
        constexpr float pi = 3.14159265f;
        const float seconds = static_cast<float>(elapsedMs) / 1000.0f;
        out.depthMm = clampDepth(holdMm + config.ditherMm * std::sin(2.0f * pi * config.ditherHz * seconds), strokeMm,
                                 config);
    }
    return out;
}

// Rewrite: the same cap is written again this long after the last write of
// it (or the start of the hold), before the drive's 3 s are up.
inline bool rewriteDue(StallKeeper keeper, uint32_t sinceLastWriteMs, const Config &config = {}) {
    return keeper == StallKeeper::Rewrite && config.rewriteEveryMs > 0 && sinceLastWriteMs >= config.rewriteEveryMs;
}

// A reading is too old to press on. A reading stamped after nowMs (it
// landed on the timer task after the caller read the clock) is fresh, not
// 49 days old: the age is signed.
inline bool telemetryLost(bool available, uint32_t readingAtMs, uint32_t nowMs, const Config &config = {}) {
    if (!available || readingAtMs == 0) return true;
    const int32_t age = static_cast<int32_t>(nowMs - readingAtMs);
    return age > static_cast<int32_t>(config.staleMs);
}

// The drive halves its output after a stall: the held force fell to about
// half of what it was early in the hold, with the cap unchanged. For the
// bench log only (docs/pressure-hold.md, test 4).
inline bool looksHalved(float earlyPercent, float nowPercent) {
    return std::isfinite(earlyPercent) && std::isfinite(nowPercent) && earlyPercent >= 10.0f &&
           nowPercent <= earlyPercent * 0.65f;
}

}  // namespace pressure_hold
