#pragma once

// Teach by hand (record a stroke): pure logic, no hardware
// (src/ossm/teach/teach.cpp runs it; docs/teach-by-hand.md has the
// procedure).
//
// On a 57AIM30 with an OSSM HAT that owns the bus in STEP/DIR:
//
//   Ready      The carriage holds where homing left it. Nothing is changed
//              until the user asks to record.
//   Arming     The servo's output cap (0x18) goes to its least (5 %, under
//              the 6.3 % at which a held carriage presses at all) and the
//              drive confirms it. Then, through the drive tuning layer,
//              the softest gains of the Stiffness table (0x05/0x06/0x07):
//              Guided. Free also tries 0x01 = 0 and disables the motor on
//              its enable line (ENA HIGH), so the shaft turns freely; it is
//              enabled again at the least cap before the gains go back, and
//              the machine homes before the next play.
//   Recording  The user moves the rod by hand. Every telemetry reading of
//              the carriage (0x16/0x17) moves the STEP target to it (the
//              follower), so the servo never has a target to pull back to
//              and the following error stays small (no overflow alarm, and
//              nothing to snap back to when the output comes on again).
//              The carriage's depth is logged every tickMs until the user
//              stops, or for at most maxRecordMs (the drawn-pattern player's
//              longest cycle).
//   Finishing  The follower stops with the target on the carriage, the
//              drive's own 0x01 and gains go back (the cap stays at its
//              least), and the home is checked: commanded and measured
//              carriage must agree, and the readings must not have dropped
//              out (the telemetry continuity) or the machine homes again
//              before the next mode.
//   Review     The log becomes a drawn pattern (toPattern below): 64 Q16
//              samples over one cycle of the recorded length, normalized to
//              the travel the hand covered, plus the Depth and Stroke that
//              put that travel back where it was recorded.
//
// Replay is the drawn-pattern player's (Streaming, double press): it
// starts at the curve's first minimum, the speed knob sets the tempo, and
// the Force Limit and Stiffness apply as for any drawn pattern.
//
// Every number below is a named constant that has not been measured on a
// machine yet; the bench checklist measures them (docs/teach-by-hand.md).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "drawn_waveform.h"

namespace teach {

enum class Method : uint8_t {
    Free,    // output off (0x01 = 0); Guided if the drive refuses
    Guided,  // softest gains and the least cap
};

inline const char *methodName(Method method) {
    return method == Method::Free ? "free" : "guided";
}

enum class Phase : uint8_t {
    Ready, Arming, Recording, Finishing, Review, Saved, Unavailable,
};

inline const char *phaseName(Phase phase) {
    switch (phase) {
        case Phase::Ready: return "ready";
        case Phase::Arming: return "arming";
        case Phase::Recording: return "recording";
        case Phase::Finishing: return "finishing";
        case Phase::Review: return "review";
        case Phase::Saved: return "saved";
        case Phase::Unavailable: return "unavailable";
    }
    return "?";
}

// Why a recording ended.
enum class StopCause : uint8_t {
    None,
    User,       // button, serial `teach stop`, BLE
    Full,       // maxRecordMs reached
    Lag,        // the carriage got further from the target than maxLagMm
    Telemetry,  // no fresh carriage reading for staleMs
    Guard,      // the drive guard (heat, alarm)
    Leave,      // a long press, a menu request
};

inline const char *stopCauseName(StopCause cause) {
    switch (cause) {
        case StopCause::None: return "none";
        case StopCause::User: return "user";
        case StopCause::Full: return "full";
        case StopCause::Lag: return "lag";
        case StopCause::Telemetry: return "telemetry";
        case StopCause::Guard: return "guard";
        case StopCause::Leave: return "leave";
    }
    return "?";
}

// What became of a recording.
enum class Outcome : uint8_t {
    Ok,
    TooShort,         // under the player's 500 ms once still ends are trimmed
    TooLittleTravel,  // the hand moved the rod less than minTravelMm
    NoRoom,           // no travel window (a rail of 0, or nothing past home)
    Encode,           // the samples did not make a valid drawn pattern
};

inline const char *outcomeName(Outcome outcome) {
    switch (outcome) {
        case Outcome::Ok: return "ok";
        case Outcome::TooShort: return "tooShort";
        case Outcome::TooLittleTravel: return "tooLittleTravel";
        case Outcome::NoRoom: return "noRoom";
        case Outcome::Encode: return "encode";
    }
    return "?";
}

struct Config {
    // The log: one depth every tickMs, at most maxRecordMs (the drawn
    // player's longest cycle, drawn_pattern::maxPeriodMs).
    uint32_t tickMs = 20;
    uint32_t maxRecordMs = drawn_pattern::maxPeriodMs;
    // The cap while recording, at the reference supply: under what presses
    // at all, so it comes to the register's least (drive_cap::minimumRegister,
    // 5 %), as the constant-pressure hold's slack cap.
    float slackCapPercent = 1.0f;
    // The follower: the STEP target moves to the carriage once it is this
    // far from the last target, at this speed and acceleration (fast enough
    // to keep up with a hand; the cap keeps the servo from pushing).
    float followDeadbandMm = 0.15f;
    float followMmS = 400.0f;
    float followMmS2 = 4000.0f;
    // The target never goes closer than this to either end of the measured
    // stroke, whatever the hand does with the rod.
    float keepoutMm = 2.0f;
    // Recording stops when the carriage is this far from the target for
    // lagForMs (the follower cannot keep up, or the readings are wrong).
    float maxLagMm = 15.0f;
    uint32_t lagForMs = 250;
    // No fresh carriage reading for this long stops the recording.
    uint32_t staleMs = 300;
    // A rod pushed this far past an end of the measured stroke is logged as
    // out of range (and the pattern stays inside the stroke).
    float outOfRangeMm = 0.5f;
    // Still ends: the log is trimmed to where the carriage first and last
    // moved this far from where it was at the start and at the end.
    float stillMm = 1.0f;
    uint32_t keepStillMs = 40;  // of each still end, kept
    // A recording must cover at least this much travel.
    float minTravelMm = 3.0f;
    // The pattern: this many Q16 samples (the player's most for Q16).
    uint8_t samples = 64;
    // After recording, commanded and measured carriage further apart than
    // this means the home cannot be trusted: home again before playing.
    float rehomeMm = 1.5f;
    // A reconstruction this far off the recording at any point is worth a
    // warning on the page (record fewer strokes or slower).
    float fidelityWarnMm = 3.0f;
    // The drawn player's nominal peak at 100 % Speed (docs/drawn-patterns.md).
    float nominalPeakMmS = 1000.0f;
};

inline float clampf(float value, float low, float high) {
    if (!(value == value)) return low;
    return value < low ? low : value > high ? high : value;
}

// ── Follower ──────────────────────────────────────────────────────────────

// Where the STEP target goes for a carriage measured at `measuredMm`
// (millimetres out from home): the carriage, kept inside the stroke.
inline float followTarget(float measuredMm, float strokeMm, const Config &config = Config{}) {
    const float low = config.keepoutMm;
    const float high = strokeMm - config.keepoutMm;
    if (high <= low) return low;
    return clampf(measuredMm, low, high);
}

// The target should move: it is a deadband or more from where it is.
inline bool followDue(float targetMm, float lastTargetMm, const Config &config = Config{}) {
    if (!(lastTargetMm == lastTargetMm)) return true;
    return std::fabs(targetMm - lastTargetMm) >= config.followDeadbandMm;
}

// The carriage has been too far from its target for too long. Feed every
// pass; `farSinceMs` is the caller's (0 = not far).
inline bool lagTooLarge(float lagMm, uint32_t nowMs, uint32_t &farSinceMs, const Config &config = Config{}) {
    if (!(std::fabs(lagMm) > config.maxLagMm)) {
        farSinceMs = 0;
        return false;
    }
    if (farSinceMs == 0) farSinceMs = nowMs ? nowMs : 1;
    return nowMs - farSinceMs >= config.lagForMs;
}

// The age is signed: a reading stamped after nowMs (on the timer task, after
// the caller read the clock) is fresh, not 49 days old.
inline bool readingsStale(bool available, uint32_t readingAtMs, uint32_t nowMs, const Config &config = Config{}) {
    return !available || static_cast<int32_t>(nowMs - readingAtMs) > static_cast<int32_t>(config.staleMs);
}

// ── The log ───────────────────────────────────────────────────────────────

// Depths in tenths of a millimetre, one per tick, into storage the caller
// owns (3000 entries = 6 KB for 60 s at 20 ms).
class Recorder {
  public:
    void start(int16_t *storage, size_t capacity, float strokeMm, const Config &config = Config{}) {
        data_ = storage;
        capacity_ = capacity;
        maxCount_ = config.tickMs ? config.maxRecordMs / config.tickMs : capacity;
        if (maxCount_ > capacity) maxCount_ = capacity;
        strokeMm_ = strokeMm;
        outOfRangeMm_ = config.outOfRangeMm;
        count_ = 0;
        outOfRange_ = 0;
        deepestSeen_ = -1e9f;
        shallowestSeen_ = 1e9f;
    }
    // False once full (nothing more is kept).
    bool add(float depthMm) {
        if (!data_ || count_ >= maxCount_) return false;
        if (depthMm < -outOfRangeMm_ || depthMm > strokeMm_ + outOfRangeMm_) ++outOfRange_;
        if (depthMm > deepestSeen_) deepestSeen_ = depthMm;
        if (depthMm < shallowestSeen_) shallowestSeen_ = depthMm;
        const float kept = clampf(depthMm, 0, strokeMm_);
        data_[count_++] = static_cast<int16_t>(std::lround(kept * 10.0f));
        return true;
    }
    bool full() const { return count_ >= maxCount_; }
    size_t count() const { return count_; }
    const int16_t *data() const { return data_; }
    uint32_t outOfRange() const { return outOfRange_; }
    // As measured, before keeping it inside the stroke.
    float deepestSeenMm() const { return count_ ? deepestSeen_ : NAN; }
    float shallowestSeenMm() const { return count_ ? shallowestSeen_ : NAN; }

  private:
    int16_t *data_ = nullptr;
    size_t capacity_ = 0;
    size_t maxCount_ = 0;
    size_t count_ = 0;
    float strokeMm_ = 0;
    float outOfRangeMm_ = 0.5f;
    uint32_t outOfRange_ = 0;
    float deepestSeen_ = 0;
    float shallowestSeen_ = 0;
};

// ── Log to drawn pattern ─────────────────────────────────────────────────

struct Pattern {
    // Hex Q16 samples as the drawn-pattern player and the saved-pattern
    // library take them (SampleFormat::Q16), NUL-terminated.
    char hex[2 * drawn_pattern::maxSamples + 1] = {};
    size_t length = 0;
    uint32_t periodMs = 0;
    // The travel window: shallowest and deepest sample, mm out from home.
    float loMm = 0;
    float hiMm = 0;
    // Depth and Stroke (0-100) that make the player's window that travel
    // on this machine (streaming_logic: deepest = rail x depth, shallowest
    // = deepest x (1 - stroke)).
    float depthPercent = 0;
    float strokePercent = 0;
    // The part of the log that was used (still ends trimmed), in ticks.
    size_t first = 0;
    size_t last = 0;
    // How far the player's curve is from the recording (mm), over the log
    // that was used: root mean square and the worst point.
    float rmsErrorMm = 0;
    float maxErrorMm = 0;
    // The fastest the hand moved (mm/s, over 100 ms) and the Speed that
    // asks the player for about that peak (a hint: the player sets its own
    // tempo from the curve and its limits).
    float peakMmS = 0;
    float realTimeSpeedPercent = 0;
};

// The log's still ends: the first tick where the carriage has moved stillMm
// from where it started, and the last where it was still stillMm from where
// it ended, widened by keepStillMs each side.
inline void trimmed(const int16_t *log, size_t count, const Config &config, size_t &first, size_t &last) {
    first = 0;
    last = count ? count - 1 : 0;
    if (count < 2) return;
    const int threshold = static_cast<int>(std::lround(config.stillMm * 10.0f));
    const size_t keep = config.tickMs ? config.keepStillMs / config.tickMs : 0;
    size_t a = 0;
    while (a < count && std::abs(log[a] - log[0]) < threshold) ++a;
    size_t b = count - 1;
    while (b > 0 && std::abs(log[b] - log[count - 1]) < threshold) --b;
    if (a >= count || b == 0 || a > b) return;  // never moved: keep it all
    first = a > keep ? a - keep : 0;
    last = b + keep < count ? b + keep : count - 1;
}

// The log's value at fractional tick `t` (inside [first, last]), averaged
// over `window` ticks centred there, wrapping round the cycle: the player
// joins the end to the start, and the average keeps the 64 samples from
// aliasing a recording longer than 64 ticks.
inline float averaged(const int16_t *log, size_t first, size_t n, double t, size_t window) {
    if (window < 1) window = 1;
    const double start = t - (window - 1) / 2.0;
    double sum = 0;
    for (size_t k = 0; k < window; ++k) {
        long index = static_cast<long>(std::lround(start + k));
        index %= static_cast<long>(n);
        if (index < 0) index += static_cast<long>(n);
        sum += log[first + static_cast<size_t>(index)];
    }
    return static_cast<float>(sum / window / 10.0);
}

inline char hexDigit(unsigned value) { return static_cast<char>(value < 10 ? '0' + value : 'a' + value - 10); }

// The log (tenths of a mm per tick) as a drawn pattern, for a machine whose
// measured stroke is `railMm`.
inline Outcome toPattern(const int16_t *log, size_t count, float railMm, Pattern &out,
                         const Config &config = Config{}) {
    out = Pattern{};
    if (!log || count < 2 || !(railMm > 0)) return Outcome::NoRoom;
    trimmed(log, count, config, out.first, out.last);
    const size_t n = out.last - out.first + 1;
    const uint64_t durationMs = static_cast<uint64_t>(n) * config.tickMs;
    if (durationMs < drawn_pattern::minPeriodMs) return Outcome::TooShort;
    out.periodMs = static_cast<uint32_t>(durationMs > drawn_pattern::maxPeriodMs ? drawn_pattern::maxPeriodMs
                                                                                    : durationMs);
    // The travel the hand covered.
    int16_t low = log[out.first], high = log[out.first];
    for (size_t i = out.first; i <= out.last; ++i) {
        if (log[i] < low) low = log[i];
        if (log[i] > high) high = log[i];
    }
    if ((high - low) / 10.0f < config.minTravelMm) return Outcome::TooLittleTravel;
    // Samples at equal steps of the cycle: sample i at tick i x n / count.
    size_t samples = config.samples;
    if (samples < drawn_pattern::minSamples) samples = drawn_pattern::minSamples;
    if (samples > drawn_pattern::maxSamples / 2) samples = drawn_pattern::maxSamples / 2;  // Q16: 4 digits each
    const size_t window = n / samples > 1 ? n / samples : 1;
    float values[drawn_pattern::maxSamples / 2];
    float lo = 1e9f, hi = -1e9f;
    for (size_t i = 0; i < samples; ++i) {
        const double t = static_cast<double>(i) * n / samples;
        values[i] = averaged(log, out.first, n, t, window);
        if (values[i] < lo) lo = values[i];
        if (values[i] > hi) hi = values[i];
    }
    if (hi - lo < config.minTravelMm) return Outcome::TooLittleTravel;
    if (!(hi > 0) || hi > railMm + 0.05f) return Outcome::NoRoom;
    out.loMm = lo;
    out.hiMm = hi;
    out.depthPercent = clampf(100.0f * hi / railMm, 0, 100);
    out.strokePercent = clampf(100.0f * (hi - lo) / hi, 0, 100);
    for (size_t i = 0; i < samples; ++i) {
        const float share = (values[i] - lo) / (hi - lo);
        const unsigned q = static_cast<unsigned>(std::lround(clampf(share, 0, 1) * 65535.0f));
        out.hex[4 * i + 0] = hexDigit((q >> 12) & 0xF);
        out.hex[4 * i + 1] = hexDigit((q >> 8) & 0xF);
        out.hex[4 * i + 2] = hexDigit((q >> 4) & 0xF);
        out.hex[4 * i + 3] = hexDigit(q & 0xF);
    }
    out.length = 4 * samples;
    out.hex[out.length] = '\0';
    // How close the player's curve comes to what was recorded.
    drawn_pattern::Waveform curve;
    if (!curve.decode(out.hex, out.length, out.periodMs, drawn_pattern::SampleFormat::Q16)) return Outcome::Encode;
    double squares = 0;
    float worst = 0;
    for (size_t j = 0; j < n; ++j) {
        const double phase = static_cast<double>(j) / n;
        const float played = lo + (hi - lo) * static_cast<float>(curve.position(phase));
        const float error = std::fabs(played - log[out.first + j] / 10.0f);
        squares += static_cast<double>(error) * error;
        if (error > worst) worst = error;
    }
    out.rmsErrorMm = static_cast<float>(std::sqrt(squares / n));
    out.maxErrorMm = worst;
    // The hand's fastest, over 100 ms.
    const size_t span = config.tickMs ? (100 + config.tickMs - 1) / config.tickMs : 5;
    float peak = 0;
    for (size_t j = out.first; j + span <= out.last; ++j) {
        const float speed = std::fabs(log[j + span] - log[j]) / 10.0f / (span * config.tickMs / 1000.0f);
        if (speed > peak) peak = speed;
    }
    out.peakMmS = peak;
    out.realTimeSpeedPercent = clampf(100.0f * peak / config.nominalPeakMmS, 1, 100);
    return Outcome::Ok;
}

// ── After recording ──────────────────────────────────────────────────────

// The home cannot be trusted for the next mode: the target and the
// carriage disagree, the readings dropped out while the rod was moved by
// hand (the telemetry continuity changed), or the rod was pushed past the
// rear end of the stroke, where homing's reference may have slipped.
inline bool needsRehome(float commandedMm, float measuredMm, bool continuityChanged, float shallowestSeenMm,
                        const Config &config = Config{}) {
    if (continuityChanged) return true;
    if (!(commandedMm == commandedMm) || !(measuredMm == measuredMm)) return true;
    if (std::fabs(commandedMm - measuredMm) > config.rehomeMm) return true;
    return shallowestSeenMm == shallowestSeenMm && shallowestSeenMm < -config.rehomeMm;
}

// ── Where to save ────────────────────────────────────────────────────────

constexpr const char *namePrefix = "Taught";

// The first empty slot, else the first one teach by hand saved before (its
// name starts "Taught"), else -1 (the user picks one to replace).
inline int chooseSlot(const bool occupied[], const char *const names[], size_t slots) {
    for (size_t i = 0; i < slots; ++i)
        if (!occupied[i]) return static_cast<int>(i);
    for (size_t i = 0; i < slots; ++i)
        if (names[i] && std::strncmp(names[i], namePrefix, std::strlen(namePrefix)) == 0) return static_cast<int>(i);
    return -1;
}

// "Taught <slot + 1>"; returns the length.
inline size_t slotName(int slot, char *out, size_t size) {
    const int written = std::snprintf(out, size, "%s %d", namePrefix, slot + 1);
    return written > 0 ? static_cast<size_t>(written) : 0;
}

}  // namespace teach
