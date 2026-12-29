#pragma once

#include <functional>

#include "../test_guarded_moves/ossm.h"
#include "structs/SettingPercents.h"

extern SettingPercents settings;

namespace ossm {

// What homing has measured, and what of it Stroke Engine uses.
constexpr double travelMm = 160, farEndMm = travelMm - 2 * 6;

// Stroke Engine with its real play loop (stroke_engine.cpp) and the real
// StrokeEngine, on the simulated OSSM, from its start with `settings`. A body,
// never quite still, holds the carriage at about 60 mm, and the Force Limit has
// it stay there.
// Every ms `person` is asked, and told whether the play loop waits for the
// strokes just then. The session ends with false.
void playStrokeEngine(const std::function<bool(bool loopWaits)> &person);
// What held the carriage gives way.
void bodyGivesWay();

}  // namespace ossm
