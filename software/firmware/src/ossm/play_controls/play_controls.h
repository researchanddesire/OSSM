#ifndef OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
#define OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H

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

}  // namespace play_controls

#endif  // OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
