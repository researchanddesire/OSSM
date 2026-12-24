// BENCH ONLY, never part of a release or a pull request.
#pragma once

#include <cstdint>

namespace own_hand {

// `own ...`, see ownHand.cpp. True if it was one of these.
bool consoleCommand(const char *command);

// True when the speed knob is pretended to stand at `percent`.
bool knob(float &percent);

// True while a remote's request for a mode goes nowhere.
bool deaf(const char *command);

// True while a home is to say that its belt slipped.
bool beltSlips();

// How long a pass may look for its stop. Short for a home that is meant to
// fail: the long way to the far stop ends in between, by the firmware's own rule.
uint32_t passLimitMs(uint32_t usual);

}  // namespace own_hand
