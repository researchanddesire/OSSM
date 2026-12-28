#ifndef OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
#define OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H

#include "stroke_points_logic.h"
#include "utils/StrokeEngineHelper.h"

namespace play_controls {

/**
 * Draw and run the play controls display
 * Shows speed, stroke, sensation, depth controls during operation
 */
void drawPlayControls();
// Header bar's task: opens a page that found no memory (services/pageTask.h).
void askForPageAgain();
void setRemoteControl(PlayControls control, float value);
// Force Limit over BLE, 0-100 % (100 = off). Works in every play mode.
void setRemoteForce(float value);

// The nearest and the deepest point of the stroke (docs/stroke-points.md),
// in percent of the rail. Both are another way to read and set Stroke and
// Depth. Outside the play modes that have them, the first gives false and the
// second changes nothing and gives false.
bool readPoint(stroke_points::Point point, float &value);
bool setRemotePoint(stroke_points::Point point, float value);

// Whether the knob sets the two points in place of Depth and Stroke. Chosen
// in the menu and kept over a restart: loadKnobChoice() reads it at boot.
void loadKnobChoice();
bool knobSetsPoints();
void togglePointsKnob();
// What the knob starts from when `control` gets it.
float knobValue(PlayControls control);

}  // namespace play_controls

#endif  // OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
