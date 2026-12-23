#pragma once

// Drive tuning: the 57AIM30 servo's loop and output settings, written to its
// RAM only and put back to the drive's own values afterwards
// (src/services/driveTuning.h). Header-only so the rules below run in the
// native tests (test/test_drive_tuning).
//
// Only these registers may ever be written by the tuning layer:
//   0x03 acceleration ramp (rpm/s; 60000 = none, 60001-60098 = feedforward)
//   0x05 speed loop P      (0-10000 = 0.0-10.0; the units digit's parity
//                           selects the STEP edge, so it is kept)
//   0x06 speed loop integral time (2-2000 ms; longer = softer)
//   0x07 position loop KP  (60-30000; the units digit's parity selects the
//                           alarm output's polarity, so it is kept)
//   0x18 output cap        (tenths of a percent; the units digit is the stall
//                           alarm time and is always 0: no stall alarm)
//   0x01 drive output enable (teach by hand only: the only value ever set is
//                           0, output off; the drive's own value, bit 0 set,
//                           goes back exactly as read. docs/ossm-hat.md says a
//                           drive in STEP/DIR control answers 0 and keeps its
//                           value: the layer then reports Rejected, and teach
//                           by hand records with low gains and cap instead)
// Never 0x14 (save to EEPROM), 0x00 (control mode), 0x04 or 0x08 (factory
// internals), 0x09-0x0B (direction and gear) or 0x19 (power-up homing).

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace drive_tuning {

constexpr uint16_t outputEnableRegister = 0x01;
constexpr uint16_t accelerationRegister = 0x03;
constexpr uint16_t speedGainRegister = 0x05;
constexpr uint16_t speedIntegralRegister = 0x06;
constexpr uint16_t positionGainRegister = 0x07;
constexpr uint16_t outputCapRegister = 0x18;
constexpr uint16_t following0Register = 0x0C;  // low word of the following error
constexpr uint16_t following1Register = 0x0D;  // high word

// 0x01 is last: a restore writes in this order, so the gains and the ramp are
// the drive's own again before its output comes back on.
constexpr size_t registerCount = 6;
constexpr uint16_t registers[registerCount] = {
    accelerationRegister, speedGainRegister, speedIntegralRegister,
    positionGainRegister, outputCapRegister, outputEnableRegister};
// The registers a tuning session is about (the Drive Tuning Lab's), without
// 0x01: the first five. The NVS record of firmware before 0x01 held these.
constexpr size_t tuningRegisterCount = 5;

// The full read the HAT reader takes (registers 0x00 to 0x19), as stored in
// OssmHatDriveConfig::frame: address, function, byte count, 52 data bytes, CRC.
constexpr size_t configFrameBytes = 57;
constexpr uint16_t configRegisters = 26;

// 819.2 encoder counts per millimetre on the stock 20-tooth GT2 pulley.
constexpr float countsPerMm = 32768.0f / 40.0f;

// Index into `registers`, or -1 for a register the tuning layer never writes.
inline int indexOf(uint16_t reg) {
    for (size_t i = 0; i < registerCount; ++i)
        if (registers[i] == reg) return static_cast<int>(i);
    return -1;
}
inline bool tunable(uint16_t reg) { return indexOf(reg) >= 0; }

// The bit that stands for `reg` in a session's register mask (bit i for
// registers[i]), or 0 for a register the tuning layer never writes. Name the
// register: its place in the list has moved before.
inline uint8_t maskOf(uint16_t reg) {
    const int index = indexOf(reg);
    return index < 0 ? 0 : static_cast<uint8_t>(1u << index);
}

struct Range {
    uint16_t minimum;
    uint16_t maximum;
};

// What the tuning layer sets: the manual's own ranges (YZ-AIM v2.55), so the
// live screen can reach any value the drive takes (Alex, 2026-12-14). Only
// the acceleration ramp keeps a floor of 100 rpm/s: near 0 the servo cannot
// move the carriage at all. 0x18 tops out at 600 (units digit 0).
inline Range rangeOf(uint16_t reg) {
    switch (reg) {
        case accelerationRegister: return {100, 60098};
        case speedGainRegister: return {0, 10000};
        case speedIntegralRegister: return {2, 2000};
        case positionGainRegister: return {60, 30000};
        case outputCapRegister: return {0, 600};
        case outputEnableRegister: return {0, 0};  // off is the only setting
        default: return {0, 0};
    }
}

// Whether the low digit of the register carries a side effect that must be
// kept as the drive had it (its parity on 0x05 and 0x07).
inline bool keepsParity(uint16_t reg) {
    return reg == speedGainRegister || reg == positionGainRegister;
}

// The value the layer writes for `wanted`, given the drive's own value:
// clamped to the range, with 0x05/0x07 keeping the original's parity
// (STEP edge, alarm polarity) and 0x18's units digit 0 (no stall alarm).
// 0 for a register that is never written.
inline uint16_t shape(uint16_t reg, int32_t wanted, uint16_t original) {
    if (!tunable(reg)) return 0;
    const Range range = rangeOf(reg);
    int32_t value = wanted;
    if (value < range.minimum) value = range.minimum;
    if (value > range.maximum) value = range.maximum;
    if (keepsParity(reg)) {
        value = value - (value % 2) + (original % 2);
        if (value > range.maximum) value -= 2;
        if (value < range.minimum) value += 2;
    }
    if (reg == outputCapRegister) {
        value -= value % 10;
        if (value < range.minimum) value = range.minimum;
    }
    if (reg == outputEnableRegister) value = 0;
    return static_cast<uint16_t>(value);
}

// The floors a value written during play keeps (Stiffness and its turn-round
// steps through live_tune::stepToward): a speed loop P near 0 or an output
// cap near 0 makes a servo that cannot move or hold the carriage at all. Only
// the Drive Tuning Lab (development builds) reaches the whole range above.
inline Range playRangeOf(uint16_t reg) {
    Range range = rangeOf(reg);
    if (reg == speedGainRegister && range.minimum < 100) range.minimum = 100;
    if (reg == outputCapRegister && range.minimum < 50) range.minimum = 50;
    return range;
}

// shape() inside playRangeOf().
inline uint16_t shapeForPlay(uint16_t reg, int32_t wanted, uint16_t original) {
    const Range range = playRangeOf(reg);
    if (wanted < range.minimum) wanted = range.minimum;
    return shape(reg, wanted, original);
}

// A value the UART owner may send as a setting: tunable, in range, and with
// the side effects of its low digit unchanged from what the drive holds now.
// Putting an original back is checked with originalUsable() instead: the
// drive's own value is written back exactly as it was read.
inline bool writable(uint16_t reg, uint16_t value, uint16_t held) {
    if (!tunable(reg)) return false;
    const Range range = rangeOf(reg);
    if (value < range.minimum || value > range.maximum) return false;
    if (keepsParity(reg) && (value % 2) != (held % 2)) return false;
    if (reg == outputCapRegister && value % 10 != 0) return false;
    if (reg == outputEnableRegister && value != 0) return false;
    return true;
}

// The original value of a register as the drive holds it: usable only when
// it is in the manual's range. A drive that reads 0 for 0x05 or 0x07 (or a
// cap under 10 %) is not one to tune.
inline bool originalUsable(uint16_t reg, uint16_t value) {
    switch (reg) {
        case accelerationRegister: return value <= 60098;
        case speedGainRegister: return value >= 100 && value <= 10000;
        case speedIntegralRegister: return value >= 2 && value <= 2000;
        case positionGainRegister: return value >= 60 && value <= 30000;
        case outputCapRegister: return value >= 100 && value <= 609;
        // An enabled output (bit 0) and nothing beyond the low byte: shipped
        // motors read 7. A drive whose output is already off is not one to
        // switch off and "restore".
        case outputEnableRegister: return (value & 1u) != 0 && value <= 0xFF;
        default: return false;
    }
}

// Whether the drive holds `wanted` when it reads `read`. 0x01's bits above
// bit 0 carry status, not settings (shipped motors read 7; 15 is read with
// ENA high, e.g. just after a flash; a 0 write reads back 6 on the bench
// drive): only bit 0, the output enable, is compared.
inline bool holds(uint16_t reg, uint16_t read, uint16_t wanted) {
    if (reg == outputEnableRegister) return (read & 1u) == (wanted & 1u);
    return read == wanted;
}

// What puts a register's original back. For 0x01 that is the output enable
// alone (1, as the HAT's serial enable writes it): the status bits read in
// the original are not written back.
inline uint16_t restoreValue(uint16_t reg, uint16_t original) {
    if (reg == outputEnableRegister) return static_cast<uint16_t>(original & 1u);
    return original;
}

inline uint16_t be16(const uint8_t *p) {
    return static_cast<uint16_t>((p[0] << 8) | p[1]);
}

// A register's value out of the full read.
inline uint16_t fromFrame(const uint8_t *frame, uint16_t reg) {
    return be16(frame + 3 + 2 * reg);
}

// The following error out of the full read: registers 0x0C/0x0D, low word
// first, the target's place minus the carriage's, in encoder counts.
inline int32_t followingErrorCounts(const uint8_t *frame) {
    const uint32_t low = fromFrame(frame, following0Register);
    const uint32_t high = fromFrame(frame, following1Register);
    return static_cast<int32_t>((high << 16) | low);
}

// What is kept in NVS while the drive holds values this firmware wrote: the
// drive's own values, so that a restart of the processor (which the servo
// stays powered through, keeping its RAM) still puts them back.
struct Record {
    uint8_t mask = 0;  // bit i: registers[i] has an original on record
    uint16_t values[registerCount] = {};

    bool any() const { return mask != 0; }
    bool has(size_t i) const { return i < registerCount && (mask & (1u << i)) != 0; }
    void set(size_t i, uint16_t value) {
        if (i >= registerCount) return;
        mask = static_cast<uint8_t>(mask | (1u << i));
        values[i] = value;
    }
};

constexpr uint8_t recordMagic = 0xD7;
constexpr uint8_t recordVersion = 2;
constexpr size_t recordBytes = 3 + 2 * registerCount + 1;
// Version 1 (before 0x01): the first five registers. Still read, so a
// restart into this firmware puts back what older firmware left.
constexpr uint8_t recordVersion1 = 1;
constexpr size_t recordBytes1 = 3 + 2 * tuningRegisterCount + 1;

inline uint8_t recordChecksum(const uint8_t *bytes, size_t length) {
    uint8_t sum = 0x5A;
    for (size_t i = 0; i < length; ++i) sum = static_cast<uint8_t>((sum << 1 | sum >> 7) ^ bytes[i]);
    return sum;
}

inline void encode(const Record &record, uint8_t out[recordBytes]) {
    out[0] = recordMagic;
    out[1] = recordVersion;
    out[2] = record.mask;
    for (size_t i = 0; i < registerCount; ++i) {
        out[3 + 2 * i] = static_cast<uint8_t>(record.values[i] >> 8);
        out[4 + 2 * i] = static_cast<uint8_t>(record.values[i] & 0xFF);
    }
    out[recordBytes - 1] = recordChecksum(out, recordBytes - 1);
}

// False for anything that is not a record this version wrote, or one whose
// values could not be the drive's own (they would be written back).
inline bool decode(const uint8_t *bytes, size_t length, Record &out) {
    out = Record{};
    if (length < 3 || bytes[0] != recordMagic) return false;
    const bool v1 = bytes[1] == recordVersion1;
    if (!v1 && bytes[1] != recordVersion) return false;
    const size_t size = v1 ? recordBytes1 : recordBytes;
    const size_t count = v1 ? tuningRegisterCount : registerCount;
    if (length != size) return false;
    if (recordChecksum(bytes, size - 1) != bytes[size - 1]) return false;
    if (bytes[2] >> count) return false;
    Record record;
    record.mask = bytes[2];
    for (size_t i = 0; i < count; ++i) {
        record.values[i] = be16(bytes + 3 + 2 * i);
        if (record.has(i) && !originalUsable(registers[i], record.values[i])) return false;
    }
    out = record;
    return true;
}

// ── Sweeps for the bench tests ─────────────────────────────────────────────

// The settings a sweep of `reg` visits, around the drive's own value: half
// to double for the gains, half to four times the integral time (longer is
// softer), and fixed caps for 0x18. Values are shaped and repeated values
// dropped; the drive's own value is always one of them. Returns the count.
constexpr size_t maxSweep = 6;
inline size_t sweep(uint16_t reg, uint16_t original, uint16_t out[maxSweep]) {
    float factors[maxSweep] = {};
    size_t factorCount = 0;
    int32_t fixed[maxSweep] = {};
    size_t fixedCount = 0;
    switch (reg) {
        case speedGainRegister:
        case positionGainRegister: {
            const float f[] = {0.5f, 0.71f, 1.0f, 1.41f, 2.0f};
            for (float v : f) factors[factorCount++] = v;
            break;
        }
        case speedIntegralRegister: {
            const float f[] = {0.5f, 1.0f, 2.0f, 4.0f};
            for (float v : f) factors[factorCount++] = v;
            break;
        }
        case accelerationRegister: {
            const int32_t v[] = {2000, 5000, 10000, 20000, 60000};
            for (int32_t x : v) fixed[fixedCount++] = x;
            break;
        }
        case outputCapRegister: {
            const int32_t v[] = {150, 200, 250, 300, 400};
            for (int32_t x : v) fixed[fixedCount++] = x;
            break;
        }
        default:
            return 0;
    }
    size_t count = 0;
    auto add = [&](uint16_t value) {
        for (size_t i = 0; i < count; ++i)
            if (out[i] == value) return;
        if (count < maxSweep) out[count++] = value;
    };
    for (size_t i = 0; i < factorCount; ++i)
        add(shape(reg, static_cast<int32_t>(std::lround(original * factors[i])), original));
    for (size_t i = 0; i < fixedCount; ++i) add(shape(reg, fixed[i], original));
    // The drive's own value is always measured, as the reference.
    if (originalUsable(reg, original)) {
        const uint16_t own = reg == outputCapRegister ? shape(reg, original, original) : original;
        bool present = false;
        for (size_t i = 0; i < count; ++i) present |= out[i] == own;
        if (!present) {
            if (count == maxSweep) count--;
            out[count++] = own;
        }
    }
    // Ascending, so the table on the screen reads in order.
    for (size_t i = 1; i < count; ++i)
        for (size_t j = i; j > 0 && out[j - 1] > out[j]; --j) {
            const uint16_t t = out[j];
            out[j] = out[j - 1];
            out[j - 1] = t;
        }
    return count;
}

// The three feel presets of the push test: each scales the drive's own
// gains. Soft halves both proportional gains and doubles the integral time;
// stiff raises the gains by half and shortens the integral time.
enum class Preset : uint8_t { Soft, Stock, Stiff };
struct Gains {
    uint16_t speedGain;
    uint16_t speedIntegral;
    uint16_t positionGain;
};
inline Gains presetGains(Preset preset, Gains own) {
    float p = 1.0f, i = 1.0f;
    if (preset == Preset::Soft) { p = 0.5f; i = 2.0f; }
    if (preset == Preset::Stiff) { p = 1.5f; i = 0.7f; }
    Gains out;
    out.speedGain = shape(speedGainRegister, static_cast<int32_t>(std::lround(own.speedGain * p)), own.speedGain);
    out.speedIntegral = shape(speedIntegralRegister, static_cast<int32_t>(std::lround(own.speedIntegral * i)), own.speedIntegral);
    out.positionGain = shape(positionGainRegister, static_cast<int32_t>(std::lround(own.positionGain * p)), own.positionGain);
    return out;
}

// ── Live tuning while stroking ─────────────────────────────────────────────

// The encoder's range for a register on the live screen and where it starts
// for the value the drive holds now, in steps of the smallest change the
// register can take: 2 on 0x05/0x07 (their units digit's parity is fixed),
// 10 on 0x18 (units digit 0), 1 otherwise. The whole register range.
struct LiveDial {
    int32_t minimum;
    int32_t maximum;
    int32_t at;
};
inline int32_t liveStep(uint16_t reg) {
    if (keepsParity(reg)) return 2;
    if (reg == outputCapRegister) return 10;
    return 1;
}
inline LiveDial liveDial(uint16_t reg, uint16_t own, uint16_t now) {
    const Range range = rangeOf(reg);
    const int32_t step = liveStep(reg);
    const int32_t offset = keepsParity(reg) ? own % 2 : 0;
    const int32_t minimum = (range.minimum - offset + step - 1) / step;
    const int32_t maximum = (range.maximum - offset) / step;
    int32_t at = (static_cast<int32_t>(now) - offset) / step;
    if (at < minimum) at = minimum;
    if (at > maximum) at = maximum;
    return {minimum, maximum, at};
}
// The register value for a dial position, shaped like any other setting.
inline uint16_t liveValue(uint16_t reg, int32_t dial, uint16_t own) {
    const int32_t offset = keepsParity(reg) ? own % 2 : 0;
    return shape(reg, dial * liveStep(reg) + offset, own);
}

// Commanded positions over the last moments, so a reading can be compared
// with where the command was when the drive sampled it, not where it is by
// the time the reply arrives (at 300 mm/s a 15 ms old reading is 4.5 mm
// "behind" a carriage that is exactly on its command).
class CommandHistory {
  public:
    void add(uint32_t atMs, float depthMm) {
        at_[head_] = atMs;
        depth_[head_] = depthMm;
        head_ = (head_ + 1) % size;
        if (count_ < size) ++count_;
    }
    // The command at `atMs`, interpolated; false when it is older than the
    // history or there is none.
    bool at(uint32_t atMs, float &depthMm) const {
        if (count_ == 0) return false;
        int newer = -1;
        for (int i = 0; i < count_; ++i) {
            const int index = (head_ - 1 - i + size) % size;
            if (static_cast<int32_t>(at_[index] - atMs) <= 0) {
                if (newer < 0) {
                    depthMm = depth_[index];  // newer than every entry
                    return true;
                }
                const float span = static_cast<float>(at_[newer] - at_[index]);
                const float t = span > 0 ? static_cast<float>(atMs - at_[index]) / span : 0.0f;
                depthMm = depth_[index] + (depth_[newer] - depth_[index]) * t;
                return true;
            }
            newer = index;
        }
        return false;
    }

  private:
    static constexpr int size = 64;
    uint32_t at_[size] = {};
    float depth_[size] = {};
    int head_ = 0;
    int count_ = 0;
};

// ── Measurements ───────────────────────────────────────────────────────────

// A move from one standstill to another and the time after it: how far the
// carriage trailed the command on the way, how far it went past the end, how
// long it took to come within `toleranceMm` and stay there, and how often it
// swung across the end. Distances in millimetres along the move's direction;
// `error` is the commanded position minus the measured one.
class StepAnalyzer {
  public:
    explicit StepAnalyzer(float toleranceMm = 0.1f, uint32_t holdMs = 100)
        : tolerance_(toleranceMm), hold_(holdMs) {}

    void start(float fromMm, float toMm, uint32_t atMs) {
        *this = StepAnalyzer(tolerance_, hold_);
        direction_ = toMm >= fromMm ? 1.0f : -1.0f;
        target_ = toMm;
        startMs_ = atMs;
        started_ = true;
    }

    // The command arrived at its end (the pulse generator stopped).
    void commandDone(uint32_t atMs) {
        if (!started_ || doneMs_ != 0) return;
        doneMs_ = atMs ? atMs : 1;
    }

    void sample(uint32_t atMs, float commandedMm, float measuredMm, float amps) {
        if (!started_) return;
        ++samples_;
        if (std::isfinite(amps) && amps > peakAmps_) peakAmps_ = amps;
        const float lag = (commandedMm - measuredMm) * direction_;
        if (doneMs_ == 0) {
            if (std::fabs(lag) > peakLag_) peakLag_ = std::fabs(lag);
            return;
        }
        // After the command stopped: everything is measured against the end.
        const float error = (target_ - measuredMm) * direction_;  // > 0: short of it
        const float past = -error;
        if (past > overshoot_) overshoot_ = past;
        const bool outside = std::fabs(error) >= tolerance_;
        if (outside) lastOutsideMs_ = atMs;
        const int side = error > tolerance_ * 0.5f ? 1 : (error < -tolerance_ * 0.5f ? -1 : 0);
        if (side != 0) {
            if (lastSide_ != 0 && side != lastSide_) ++crossings_;
            lastSide_ = side;
        }
        lastMs_ = atMs;
        tail_[tailNext_] = error;
        tailNext_ = (tailNext_ + 1) % tailLength;
        if (tailCount_ < tailLength) ++tailCount_;
    }

    bool started() const { return started_; }
    bool commandFinished() const { return doneMs_ != 0; }
    uint32_t moveMs() const { return doneMs_ ? doneMs_ - startMs_ : 0; }
    float peakLagMm() const { return peakLag_; }
    float overshootMm() const { return overshoot_; }
    float peakAmps() const { return peakAmps_; }
    uint32_t crossings() const { return crossings_; }
    uint32_t samples() const { return samples_; }

    // Time from the command's end until the carriage came within tolerance
    // for good; false while it is not yet settled (or has not been for
    // `holdMs` by the last sample).
    bool settled() const {
        if (doneMs_ == 0 || lastMs_ == 0) return false;
        const uint32_t since = lastOutsideMs_ ? lastOutsideMs_ : doneMs_;
        return lastMs_ - since >= hold_;
    }
    uint32_t settleMs() const {
        if (doneMs_ == 0) return 0;
        return lastOutsideMs_ > doneMs_ ? lastOutsideMs_ - doneMs_ : 0;
    }
    // The mean of the last few errors (short of the end > 0).
    float finalErrorMm() const {
        if (tailCount_ == 0) return 0;
        float sum = 0;
        for (size_t i = 0; i < tailCount_; ++i) sum += tail_[i];
        return sum / static_cast<float>(tailCount_);
    }

  private:
    static constexpr size_t tailLength = 8;
    float tolerance_;
    uint32_t hold_;
    bool started_ = false;
    float direction_ = 1.0f;
    float target_ = 0;
    uint32_t startMs_ = 0;
    uint32_t doneMs_ = 0;
    uint32_t lastMs_ = 0;
    uint32_t lastOutsideMs_ = 0;
    float peakLag_ = 0;
    float overshoot_ = 0;
    float peakAmps_ = 0;
    int lastSide_ = 0;
    uint32_t crossings_ = 0;
    uint32_t samples_ = 0;
    float tail_[tailLength] = {};
    size_t tailNext_ = 0;
    size_t tailCount_ = 0;
};

// A carriage held still while someone pushes on it: the furthest it was
// moved off its place, the current at that moment, and where it settled
// once let go (the last few readings).
class PushAnalyzer {
  public:
    void start(float holdMm) { *this = PushAnalyzer(); hold_ = holdMm; started_ = true; }
    void sample(float measuredMm, float amps) {
        if (!started_) return;
        const float off = std::fabs(measuredMm - hold_);
        if (off > peak_) {
            peak_ = off;
            ampsAtPeak_ = std::isfinite(amps) ? amps : 0;
        }
        if (std::isfinite(amps) && amps > peakAmps_) peakAmps_ = amps;
        last_[next_] = measuredMm - hold_;
        next_ = (next_ + 1) % 8;
        if (count_ < 8) ++count_;
    }
    float peakMm() const { return peak_; }
    float ampsAtPeak() const { return ampsAtPeak_; }
    float peakAmps() const { return peakAmps_; }
    // Amps per millimetre at the furthest push: higher = stiffer.
    float stiffnessAPerMm() const { return peak_ > 0.05f ? ampsAtPeak_ / peak_ : 0; }
    float restMm() const {
        if (count_ == 0) return 0;
        float sum = 0;
        for (size_t i = 0; i < count_; ++i) sum += last_[i];
        return sum / static_cast<float>(count_);
    }

  private:
    bool started_ = false;
    float hold_ = 0;
    float peak_ = 0;
    float ampsAtPeak_ = 0;
    float peakAmps_ = 0;
    float last_[8] = {};
    size_t next_ = 0;
    size_t count_ = 0;
};

// Stop a test step at once: the carriage is far off its command, the motor
// draws more than a held or moving carriage should in these tests, or the
// drive reports an alarm (0x10, encoder battery, only warns).
struct AbortLimits {
    float lagMm = 15.0f;
    float amps = 3.0f;
};
inline bool shouldAbort(const AbortLimits &limits, float lagMm, float amps, uint16_t alarm) {
    if (alarm != 0 && alarm != 0x10) return true;
    if (std::isfinite(lagMm) && std::fabs(lagMm) > limits.lagMm) return true;
    if (std::isfinite(amps) && amps > limits.amps) return true;
    return false;
}

}  // namespace drive_tuning
