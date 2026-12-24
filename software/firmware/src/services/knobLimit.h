#pragma once

// The speed knob's cap on the speed a Bluetooth controller asks for
// (lib/OSSMLogic/src/knob_limit.h, docs/app-compatibility.md). Controllers
// switch it off and on with setSpeedKnobLimit() (communication/nimble.h);
// turning the knob down brings it back whatever they asked for.
namespace knobLimit {

// The knob caps the speed now.
bool limits();

// The machine's speed, for a page that plays, with every knob reading it takes.
float speed(float knobPercent);

// The person turned the knob down and a controller asks for speed: the page
// says so, because the controller goes on showing the speed it asked for.
bool holdsControllerBack();

// A mode that opens now starts at the controller's zero, because the person
// turned the knob down in the last one and nothing has ended that since.
bool opensAtControllerZero();

// The person started a mode with the button: the controllers' choice counts
// again. Never call it for a start over Bluetooth.
void startedAtMachine();

}  // namespace knobLimit
