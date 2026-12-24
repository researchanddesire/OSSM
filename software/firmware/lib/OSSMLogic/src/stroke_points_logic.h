#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "streaming_logic.h"

// The nearest and the deepest point of a stroke as two settings
// (docs/stroke-points.md). Depth and Stroke stay the two values that are
// stored and that the machine moves by; the points are a second way to read
// and to set the same travel. Every mode makes its travel out of Depth and
// Stroke in its own way, so the way back depends on the mode too.
namespace stroke_points {

enum class Mode {
    None,               // no travel with two ends: the menu, Pressure Hold, ...
    StrokeEngine,       // from Depth back by Stroke; Warm Up Mode as well
    Streaming,          // Stroke is a share of Depth
    SimplePenetration,  // from the near end of the rail to Stroke
};
enum class Point { Nearest, Deepest };

// The settings, in percent of the measured rail.
struct Travel {
    float stroke;
    float depth;
};
struct Points {
    float nearest;
    float deepest;
};

// The two points never come closer to each other than this, in percent.
constexpr float minGap = 2.0f;
// How fast an end may move away from the other one while the machine strokes.
constexpr float growMmPerSecond = 100.0f;
// The Stroke that Stroke Engine begins with (ossmResetSettingsStrokeEngine).
constexpr float usualStroke = 50.0f;

// Limits the strokes a second in Stroke Engine. A pattern turns a stroke round
// the harder the shorter it is. When Depth is turned down, the usual Stroke
// stays set, and with it the softer turns of a long stroke. Between two close
// points there would be only the short stroke, and up to three times as many
// strokes a second. This gives it the turns of the usual one. Only the
// acceleration changes: the speed brings the carriage into a new travel.
// `acceleration` is what the pattern asks for, `most` what the machine gives.
// `part`: how much of the travel the pattern's strokes use (Pattern::strokePart).
inline float shortStrokeAcceleration(float acceleration, float most, float stroke, float usual, float part) {
    if (stroke >= usual) return acceleration;
    const float shorter = stroke / usual;
    const float longest = std::max(shorter, part);
    return std::min(acceleration * shorter, most) * longest * longest;
}

// Where the knob stands for a value: it counts whole percent, but a point can
// leave a Stroke of 62.6 %. Only a knob that stands elsewhere has been turned.
inline float knobPercent(float percent) { return std::round(percent); }

inline bool has(Mode mode, Point point) {
    if (mode == Mode::None) return false;
    return mode != Mode::SimplePenetration || point == Point::Deepest;
}

// How deep Stroke Engine gets, in percent of the rail: it keeps `keepoutMm`
// free at both ends and cuts a Depth beyond that. Without a usable rail, all
// of it.
inline float strokeEngineReach(float railMm, float keepoutMm) {
    if (!std::isfinite(railMm) || railMm <= 2 * keepoutMm) return 100.0f;
    return 100.0f * (railMm - 2 * keepoutMm) / railMm;
}

inline float clampPercent(float value) { return std::min(std::max(value, 0.0f), 100.0f); }

// Where the travel begins and ends. `reach` is strokeEngineReach(); the other
// modes use the whole rail.
inline Points pointsOf(Mode mode, Travel travel, float reach) {
    float nearest = 0, deepest = travel.depth;
    if (mode == Mode::StrokeEngine) nearest = std::min(travel.depth, reach) - travel.stroke;
    else if (mode == Mode::Streaming) nearest = travel.depth * (1 - travel.stroke / 100);
    else if (mode == Mode::SimplePenetration) deepest = travel.stroke;
    // A share of a share is off by some hundred-thousandths.
    return {clampPercent(static_cast<float>(std::lround(nearest * 100)) / 100), clampPercent(deepest)};
}

// Moves one point and leaves the other where it is: Depth and Stroke get the
// values that say so. A point that would come closer than minGap to the other
// one stops there. False, with nothing changed, when the mode doesn't have
// this point.
inline bool place(Mode mode, Point point, float value, float reach, Travel &travel) {
    if (!has(mode, point) || !std::isfinite(value)) return false;
    value = clampPercent(value);
    if (mode == Mode::SimplePenetration) {
        travel.stroke = value;
        return true;
    }
    // The deepest point that this mode really gets to.
    const float most = mode == Mode::StrokeEngine ? reach : 100.0f;
    Points at = pointsOf(mode, travel, reach);
    if (point == Point::Nearest) {
        at.nearest = std::max(0.0f, std::min(value, std::min(at.deepest, most) - minGap));
    } else {
        at.nearest = std::max(0.0f, std::min(at.nearest, most - minGap));
        at.deepest = std::max(value, at.nearest + minGap);
    }
    if (mode == Mode::StrokeEngine) {
        travel.stroke = clampPercent(std::min(at.deepest, most) - at.nearest);
    } else if (at.deepest > 0) {
        travel.stroke = clampPercent(100 * (1 - at.nearest / at.deepest));
    }
    travel.depth = at.deepest;
    return true;
}

// The travel on the machine, in millimetres or in steps from its near end.
struct Span {
    float nearest = 0;
    float deepest = 0;
};

// One step from the travel that is used now to the one that is wanted. An end
// that comes closer to the other one does so at once. An end that moves away
// goes no more than `most` further. A travel that comes back past its own
// nearest point keeps its length.
inline Span follow(Span now, Span wanted, float most) {
    const float length = std::min(wanted.deepest - wanted.nearest, now.deepest - now.nearest);
    Span next;
    next.deepest = std::min(wanted.deepest, now.deepest + most);
    if (wanted.nearest < now.nearest) next.nearest = std::max(wanted.nearest, now.nearest - most);
    // Counted back from the wanted end, so that it arrives there exactly.
    else next.nearest = std::max(now.nearest, wanted.nearest - (wanted.deepest - next.deepest));
    next.nearest = std::min(next.nearest, std::max(wanted.nearest, next.deepest - length));
    return next;
}

// Follows the wanted travel over time.
class Glide {
  public:
    bool started() const { return started_; }
    void forget() { started_ = false; }
    void start(Span at, uint32_t nowMs) {
        at_ = at;
        lastMs_ = nowMs;
        started_ = true;
    }
    Span step(Span wanted, uint32_t nowMs, float perSecond) {
        // After a longer sleep it goes on slowly instead of making up for it.
        const uint32_t elapsedMs = std::min<uint32_t>(nowMs - lastMs_, 100);
        lastMs_ = nowMs;
        at_ = follow(at_, wanted, perSecond * static_cast<float>(elapsedMs) / 1000.0f);
        return at_;
    }
    // On every pass of a mode's loop. `gradual`: a point was set since the mode
    // began, so a wider travel comes bit by bit.
    void pass(Span wanted, bool gradual, uint32_t nowMs, float perSecond) {
        if (gradual && started_) step(wanted, nowMs, perSecond);
        else start(wanted, nowMs);
    }
    Span at() const { return at_; }

  private:
    Span at_;
    uint32_t lastMs_ = 0;
    bool started_ = false;
};

// Stroke Engine's travel in millimetres. Depth and Stroke are cut to the
// travel it has, as StrokeEngine::setWindow does; a Stroke longer than Depth
// gives a nearest point below 0, where the engine stops at 0.
inline Span strokeEngineSpan(Travel travel, float railMm, float keepoutMm) {
    const float most = std::max(0.0f, railMm - 2 * keepoutMm);
    const float depth = std::min(0.01f * travel.depth * railMm, most);
    return {depth - std::min(0.01f * travel.stroke * railMm, most), depth};
}

// The travel that a streamed point is scaled into, in steps from the near end
// of the rail.
class StreamTravel {
  public:
    void pass(Travel travel, bool gradual, float railSteps, float stepsPerMm, uint32_t nowMs) {
        const int32_t length = streaming_logic::calculateMaxStroke(travel.stroke, travel.depth, railSteps);
        const int32_t nearest = streaming_logic::calculateDepthOffset(railSteps, length, travel.depth);
        glide_.pass({static_cast<float>(nearest), static_cast<float>(nearest + length)}, gradual, nowMs,
                    growMmPerSecond * stepsPerMm);
    }
    void forget() { glide_.forget(); }
    int32_t nearest() const { return static_cast<int32_t>(std::lround(glide_.at().nearest)); }
    int32_t length() const { return static_cast<int32_t>(std::lround(glide_.at().deepest)) - nearest(); }

  private:
    Glide glide_;
};

}  // namespace stroke_points
