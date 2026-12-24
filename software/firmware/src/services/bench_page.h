#pragma once

// Bench only, never merged: both forms of one rule in one image, and a knob that turns by itself.
namespace bench_page {
extern volatile bool repaired;
float knob(float real);  // the scripted turn while one is set, else the real knob
void speedCame();        // notes when a Speed 0 came over Bluetooth
void turnCounted();      // notes when a turn of the knob counted
bool command(const char *line);
}  // namespace bench_page
