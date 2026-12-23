#pragma once
// BENCH ONLY, never part of a release or a pull request: a fence around a
// drawing.
//
// Every 5 ms it looks at the servo's own reading of the carriage and at the
// pulses sent so far. A drawing that leaves its range, goes faster than it may
// or is no longer seen ends at once, as with a second press of Stop. It knows
// nothing of the drawing, its hold or the pretended wall.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace bench_fence {

struct Range {
    bool on = false;
    bool carriageOnly = false;  // a proof: only the carriage's own reading counts
    float lowMm = 0, highMm = 0;
    float carriageMmS = 0;           // both ways
    float outMmS = 0, backMmS = 0;   // the command, towards the wall and away from it
    uint32_t number = 0;        // every new setting gets the next one
};

enum class Why : uint8_t { None, Carriage, Command, CarriageSpeed, CommandSpeed, Blind };

inline const char *name(Why why) {
    switch (why) {
        case Why::Carriage: return "carriage";
        case Why::Command: return "command";
        case Why::CarriageSpeed: return "carriage speed";
        case Why::CommandSpeed: return "command speed";
        case Why::Blind: return "no readings";
        default: return "";
    }
}

struct Trip {
    Why why = Why::None;
    uint32_t atMs = 0;
    float carriageMm = NAN, commandMm = NAN, mmS = NAN;
    uint32_t gapMs = 0;         // from the reading before to the one that tripped
    uint32_t longestGapMs = 0;  // the longest wait for a reading so far
};

// Speed over a time that is long enough for the steps and the encoder. In
// microseconds: one millisecond too few in 25 would read as 4 % more speed.
template <unsigned Size>
class Speed {
  public:
    explicit constexpr Speed(uint32_t overUs) : overUs_(overUs) {}
    float add(uint32_t atUs, float mm) {
        if (count_ == Size) {
            for (unsigned i = 1; i < Size; ++i) rows_[i - 1] = rows_[i];
            --count_;
        }
        rows_[count_++] = {atUs, mm};
        for (unsigned i = count_; i-- > 0;)
            if (atUs - rows_[i].atUs >= overUs_)
                return (mm - rows_[i].mm) * 1e6f / static_cast<float>(atUs - rows_[i].atUs);
        return 0;
    }
    void clear() { count_ = 0; }

  private:
    struct Row { uint32_t atUs; float mm; };
    Row rows_[Size] = {};
    unsigned count_ = 0;
    uint32_t overUs_;
};

class Fence {
  public:
    // It watches the range only after carriage and command have been this far
    // inside, so it can be set while the carriage is still on its way there.
    static constexpr float insideMm = 2.0f;
    static constexpr uint32_t blindMs = 100;

    // Returns true once, when the drawing has to end now.
    bool look(const Range &range, uint32_t nowMs, uint32_t nowUs, bool seen, uint32_t sequence, float carriageMm,
              float commandMm) {
        if (range.number != number_) {
            number_ = range.number;
            rest();
        }
        if (!range.on || trip_.why != Why::None) return false;
        const bool fresh = seen && (!have_ || sequence != sequence_);
        uint32_t gap = 0;
        float carriageMmS = 0;
        if (fresh) {
            gap = have_ ? nowMs - readAtMs_ : 0;
            longest_ = std::max(longest_, gap);
            have_ = true;
            sequence_ = sequence;
            readAtMs_ = nowMs;
            carriageMmS = carriage_.add(nowUs, carriageMm);
        }
        const float commandMmS = command_.add(nowUs, commandMm);
        // Now and then the step counter reads one row of 2 ms short: its pulses
        // are out and the interrupt that takes the next row has not run yet.
        // That is 8 % of 25 ms, for one look when it happens and for one look
        // 25 ms later. So two looks in a row have to say it.
        const bool fast = !range.carriageOnly && (commandMmS > range.outMmS || -commandMmS > range.backMmS);
        fast_ = fast ? fast_ + 1 : 0;
        out_ = std::min(commandMmS, before_);
        back_ = std::min(-commandMmS, -before_);
        before_ = commandMmS;
        const auto within = [&](float mm, float by) { return mm > range.lowMm + by && mm < range.highMm - by; };
        if (!armed_) armed_ = fresh && within(carriageMm, insideMm) && within(commandMm, insideMm);
        Why why = Why::None;
        if (armed_ && fresh && !within(carriageMm, 0)) why = Why::Carriage;
        else if (armed_ && !range.carriageOnly && !within(commandMm, 0)) why = Why::Command;
        else if (std::fabs(carriageMmS) > range.carriageMmS) why = Why::CarriageSpeed;
        else if (fast_ >= 2) why = Why::CommandSpeed;
        else if (armed_ && nowMs - readAtMs_ > blindMs) why = Why::Blind;
        if (why == Why::None) return false;
        trip_ = {why, nowMs, carriageMm, commandMm, why == Why::CommandSpeed ? commandMmS : carriageMmS, gap, longest_};
        return true;
    }

    // No drawing plays: the next one starts afresh, inside the same range.
    void rest() {
        carriage_.clear();
        command_.clear();
        have_ = armed_ = false;
        longest_ = 0;
        fast_ = 0;
        out_ = back_ = before_ = 0;
        trip_ = {};
    }

    const Trip &trip() const { return trip_; }
    bool armed() const { return armed_; }
    uint32_t longestGapMs() const { return longest_; }
    // How fast the command goes now, by the lower one of the last two looks.
    float commandOut() const { return out_; }
    float commandBack() const { return back_; }

  private:
    // The timer comes every 5 ms, a little early now and then.
    Speed<8> carriage_{39500};
    Speed<8> command_{24500};
    uint32_t number_ = 0, sequence_ = 0, readAtMs_ = 0, longest_ = 0;
    unsigned fast_ = 0;
    float out_ = 0, back_ = 0, before_ = 0;
    bool have_ = false, armed_ = false;
    Trip trip_;
};

}  // namespace bench_fence
