#pragma once

// Bench only, never merged: pretends that the belt slipped in the tension test,
// and presses the OSSM's own button. The test itself can't be started with it.

// `benchbelt [open|slip|hold|away|click]`, answered with RAD_BENCH_BELT {...}.
bool benchBeltCommand(const char *command);
// From the button's task, where a press on the OSSM comes from.
void benchBeltButton();
// The emulator has no Bluetooth: opens the test, pretends the slip, loses the
// link, and then sends what the released remotes send when they come back, and
// what an app can ask for.
void benchBeltDemo();
// Hands a RAD BLE request to the OSSM's own handler, as the app in control.
void benchRadBle(const char *json);
