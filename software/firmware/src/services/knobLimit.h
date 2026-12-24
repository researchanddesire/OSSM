#pragma once

#include <optional>

// The speed knob's cap on the speed a Bluetooth controller asks for
// (lib/OSSMLogic/src/knob_limit.h, docs/app-compatibility.md). Controllers
// switch it off and on with setSpeedKnobLimit() (communication/nimble.h);
// turning the knob down brings it back whatever they asked for.
namespace knobLimit {

// The knob caps the speed now.
bool limits();

// For a page that plays, with every knob reading it takes. The machine's speed
// while the person holds the controllers back with the knob, otherwise nothing.
std::optional<float> heldSpeed(float knobPercent);

// The person turned the knob down and a controller asks for speed: the page
// says so, because the controller goes on showing the speed it asked for.
bool holdsControllerBack();

// The person started a mode with the button: the controllers' choice counts
// again. Never call it for a start over Bluetooth.
void startedAtMachine();

}  // namespace knobLimit
