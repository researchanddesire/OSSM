#ifndef SOFTWARE_SETTINGPERCENTS_H
#define SOFTWARE_SETTINGPERCENTS_H

#include <optional>

enum class StrokePatterns {
    SimpleStroke,
    TeasingPounding,
    RoboStroke,
    HalfnHalf,
    Deeper,
    StopNGo,
    Insist,
};

struct SettingPercents {
    float speed;
    float stroke;
    float sensation;
    float depth;
    float buffer;
    StrokePatterns pattern;
    float speedKnob;
    std::optional<float> speedBLE = std::nullopt;
    // Force Limit, 0-100 %; 100 is off. Needs an OSSM HAT (services/forceLimit.h).
    float force = 100.0f;
    // The nearest or the deepest point was set since the play mode began
    // (stroke_points_logic.h). From then on a wider travel comes bit by bit,
    // whoever sets it: a remote may still send the Depth it knew before.
    bool gradualTravel = false;
};

#endif  // SOFTWARE_SETTINGPERCENTS_H
