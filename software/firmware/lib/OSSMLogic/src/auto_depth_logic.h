#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

#include "drive_cap_logic.h"
#include "force_limit_logic.h"
#include "pressure_hold_logic.h"

// Auto-depth by touch ("Find Depth"): pure logic, no hardware
// (src/ossm/find_depth/find_depth.cpp runs it; docs/auto-depth.md has the
// procedure and the bench checklist).
//
// On a 57AIM30 with an OSSM HAT that owns the bus in STEP/DIR:
//
//   Approach  The carriage moves out slowly with the servo's output cap
//             (register 0x18) where Warm Up Mode would put it at that speed,
//             raised to the pressure hold's approach cap (20 %, measured),
//             until it meets the body: the constant-pressure hold's contact
//             detector (pressure_hold::ContactDetector: the Force Limit's
//             hold detection, a lag over what free travel trails by, or the
//             force reading over a threshold, several readings in a row;
//             lag counts only once the drive's speed reading shows the
//             carriage stopped).
//   Confirm   The STEP target stops. After a short settle, a full register
//             read (requestOssmHatDriveConfigRead) gives a fresh following
//             error (0x0C/0x0D): the contact point is the target less that
//             error, as homing finds its end stop. Without one, the measured
//             position (0x16/0x17) is used.
//   Retract   Straight away, back by `retractMm`, with the cap still low.
//   Found     Depth is the contact point less the margin (encoder, 0 to
//             maxMarginMm). The next Stroke Engine or Streaming session
//             starts at that Depth, as long as the machine is not re-homed to
//             a different rail.
//
// Every number below is a named constant not measured on a machine yet; the
// bench checklist measures them (docs/auto-depth.md).
namespace auto_depth {

struct Config {
    // Approach: as slow as the constant-pressure hold's, with Warm Up Mode's
    // cap at that speed (warmUpCapPercent) unless capPercent is set.
    float approachMmS = 15.0f;
    float approachMmS2 = 300.0f;
    float capOverridePercent = NAN;  // development builds only (`finddepth set cap`)
    // Contact: the pressure hold's detector and its thresholds.
    pressure_hold::Config contact{};
    // A contact this close to home is not a body: the carriage is still
    // leaving the rest position (the first readings are ignored as well).
    float minContactMm = 8.0f;
    // Confirm: the settle before the full read, and how long to wait for it.
    uint32_t settleMs = 150;
    uint32_t confirmWaitMs = 600;
    // The two contact points (target less following error, measured
    // position) may differ by this much before the log flags it.
    float disagreeMm = 2.0f;
    // Retract: this far back from the contact point, never past the keepout.
    float retractMm = 20.0f;
    float retractMmS = 30.0f;
    float retractMmS2 = 500.0f;
    // Margin: Depth is the contact point less this. Encoder steps of 1 mm.
    float defaultMarginMm = 10.0f;
    float maxMarginMm = 40.0f;
    // A found depth is kept for a rail within this of the one it was found on.
    float railToleranceMm = 2.0f;
    // Ends of travel: the approach never goes closer than this to the far end.
    float keepoutMm = 6.0f;
    // Lost telemetry: no new reading for this long.
    uint32_t staleMs = 300;
};

enum class Phase : uint8_t {
    Ready,        // waiting for a press
    Approach,     // moving out to find contact
    Confirm,      // stopped at contact, reading the following error
    Retracting,   // backing off after contact (or no contact)
    Found,        // a depth was found; press to touch again
    NoContact,    // the approach reached the end of travel without contact
    Aborted,      // lost telemetry, a drive guard stop or a refused cap
    Unavailable,  // this machine cannot do it (no HAT owning the bus)
};

inline const char *phaseName(Phase phase) {
    switch (phase) {
        case Phase::Ready: return "ready";
        case Phase::Approach: return "approach";
        case Phase::Confirm: return "confirm";
        case Phase::Retracting: return "retracting";
        case Phase::Found: return "found";
        case Phase::NoContact: return "noContact";
        case Phase::Aborted: return "aborted";
        case Phase::Unavailable: return "unavailable";
    }
    return "?";
}

// Why the last touch ended without a depth (Aborted, NoContact).
enum class Abort : uint8_t { None, NoContact, TooShallow, Telemetry, Guard, Cap, Leave };

inline const char *abortName(Abort reason) {
    switch (reason) {
        case Abort::None: return "none";
        case Abort::NoContact: return "noContact";
        case Abort::TooShallow: return "tooShallow";
        case Abort::Telemetry: return "telemetry";
        case Abort::Guard: return "guard";
        case Abort::Cap: return "cap";
        case Abort::Leave: return "leave";
    }
    return "?";
}

inline float clampf(float value, float low, float high) { return pressure_hold::clampf(value, low, high); }

// The cap (percent at the reference supply) Warm Up Mode's Force Limit
// setting (force_limit::warmUpPercent) asks for at the approach speed: the
// running floor at that speed plus the setting's share of the way to the
// drive's own cap. `ownPercent` is the drive's own cap (0x18 / 10), `volts`
// the supply (NAN when not known).
inline float warmUpCapPercent(float ownPercent, float volts, float speedMmS) {
    const drive_cap::Model model;
    const float floor = drive_cap::runningPercent(speedMmS);
    const float share = force_limit::shareOfPercent(static_cast<float>(force_limit::warmUpPercent));
    const float own = std::isfinite(ownPercent) && ownPercent > 0 ? ownPercent : 30.0f;
    return drive_cap::settingPercent(model, share, own, volts, floor);
}

// The cap the approach uses: the development override when set, else Warm
// Up's at the approach speed, but never under the pressure hold's approach
// cap: on the bench (2026-12-12) a 12 % cap at 15 mm/s clamped the output
// and fell 6 mm behind in free travel, so the pressure hold approaches at
// 20 %. Warm Up's own value (11-13 % here) would trail the same way.
inline float approachCapPercent(const Config &config, float ownPercent, float volts) {
    if (std::isfinite(config.capOverridePercent)) return clampf(config.capOverridePercent, 6.0f, 25.0f);
    const float warmUp = warmUpCapPercent(ownPercent, volts, config.approachMmS);
    return warmUp > config.contact.approachCapPercent ? warmUp : config.contact.approachCapPercent;
}

// Where the approach aims: the far end less the keepout.
inline float approachEndMm(float railMm, const Config &config = {}) {
    const float end = railMm - config.keepoutMm;
    return end > config.keepoutMm ? end : config.keepoutMm;
}

// The contact point from the confirm step: the stopped STEP target less the
// drive's settled following error when there is one (homing's way), else
// the measured position. NAN when neither is known.
inline float contactPointMm(float targetMm, float followingErrorMm, float measuredMm) {
    if (std::isfinite(targetMm) && std::isfinite(followingErrorMm)) return targetMm - followingErrorMm;
    return std::isfinite(measuredMm) ? measuredMm : NAN;
}

// A contact at or under minContactMm is not a body (still leaving home).
inline bool tooShallow(float contactMm, const Config &config = {}) {
    return !std::isfinite(contactMm) || contactMm <= config.minContactMm;
}

inline float clampMargin(float marginMm, const Config &config = {}) {
    return clampf(std::isfinite(marginMm) ? std::floor(marginMm + 0.5f) : config.defaultMarginMm, 0,
                  config.maxMarginMm);
}

// Where the retraction goes.
inline float retractTargetMm(float contactMm, float railMm, const Config &config = {}) {
    const float to = contactMm - config.retractMm;
    const float low = config.keepoutMm < railMm ? config.keepoutMm : 0.0f;
    return std::isfinite(to) && to > low ? to : low;
}

// Depth in millimetres out from home: the contact point less the margin,
// never negative.
inline float depthMm(float contactMm, float marginMm, const Config &config = {}) {
    if (!std::isfinite(contactMm)) return NAN;
    const float depth = contactMm - clampMargin(marginMm, config);
    return depth > 0 ? depth : 0.0f;
}

// The modes that take a found depth, and how each turns Depth (0-100) into
// millimetres out from home:
//   Stroke Engine  its origin sits at its 6 mm keepout and its deepest point
//                  is Depth x rail, never past rail - 2 x keepout
//                  (stroke_engine.cpp, StrokeEngine::setDepth): out from home
//                  = 6 + Depth x rail.
//   Streaming      the deepest point is Depth x rail out from home
//                  (streaming_logic::calculateDepthOffset).
enum class Target : uint8_t { StrokeEngine, Streaming };

constexpr float strokeEngineKeepoutMm = 6.0f;

// The Depth setting (0-100, whole) that puts the mode's deepest point at
// `depthMm` out from home, on a rail of `railMm`. NAN for no rail. A depth
// the mode cannot reach is the nearest it can.
inline float depthPercentFor(Target target, float depthMmOut, float railMm) {
    if (!std::isfinite(railMm) || railMm <= 0 || !std::isfinite(depthMmOut)) return NAN;
    float percent = 0;
    if (target == Target::StrokeEngine) {
        const float travel = railMm - 2.0f * strokeEngineKeepoutMm;
        const float within = clampf(depthMmOut - strokeEngineKeepoutMm, 0, travel > 0 ? travel : 0);
        percent = 100.0f * within / railMm;
    } else {
        percent = 100.0f * clampf(depthMmOut, 0, railMm) / railMm;
    }
    // Rounded down: never deeper than found.
    return clampf(std::floor(percent + 1e-3f), 0, 100);
}

// The other way round, for the log and the page: millimetres out from home
// of a Depth setting.
inline float depthMmOf(Target target, float percent, float railMm) {
    if (!std::isfinite(railMm) || railMm <= 0) return NAN;
    const float share = clampf(percent, 0, 100) / 100.0f;
    if (target == Target::StrokeEngine) {
        const float travel = railMm - 2.0f * strokeEngineKeepoutMm;
        const float within = share * railMm;
        return strokeEngineKeepoutMm + (within < travel ? within : (travel > 0 ? travel : 0));
    }
    return share * railMm;
}

// What a play mode takes from a found depth: the Depth setting, when the
// machine is still on the rail it was found on.
struct Found {
    bool valid = false;
    float contactMm = NAN;
    float marginMm = 10.0f;
    float railMm = 0;
};

inline bool appliesTo(const Found &found, float railMm, const Config &config = {}) {
    return found.valid && std::isfinite(found.contactMm) && std::isfinite(railMm) && railMm > 0 &&
           std::fabs(found.railMm - railMm) <= config.railToleranceMm;
}

inline float depthPercentFrom(const Found &found, Target target, float railMm, const Config &config = {}) {
    if (!appliesTo(found, railMm, config)) return NAN;
    return depthPercentFor(target, depthMm(found.contactMm, found.marginMm, config), railMm);
}

// Repeatability over several touches (the bench's `finddepth repeat`):
// mean, spread (largest less smallest) and standard deviation.
struct Spread {
    size_t count = 0;
    float meanMm = NAN;
    float rangeMm = NAN;
    float sdMm = NAN;
};

inline Spread spreadOf(const float *values, size_t count) {
    Spread out;
    double sum = 0;
    float low = INFINITY, high = -INFINITY;
    for (size_t i = 0; i < count; ++i) {
        if (!std::isfinite(values[i])) continue;
        ++out.count;
        sum += values[i];
        if (values[i] < low) low = values[i];
        if (values[i] > high) high = values[i];
    }
    if (out.count == 0) return out;
    const double mean = sum / out.count;
    double squares = 0;
    for (size_t i = 0; i < count; ++i)
        if (std::isfinite(values[i])) squares += (values[i] - mean) * (values[i] - mean);
    out.meanMm = static_cast<float>(mean);
    out.rangeMm = high - low;
    out.sdMm = static_cast<float>(std::sqrt(squares / out.count));
    return out;
}

}  // namespace auto_depth
