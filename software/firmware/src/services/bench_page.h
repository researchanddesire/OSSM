#pragma once

// Bench only, never merged: both forms of one rule in one image, and a knob that turns by itself.
namespace bench_page {
extern volatile bool repaired;
float knob(float real);  // the scripted turn while one is set, else the real knob
void zeroCame();         // a Speed 0 from Bluetooth
void tookBack();         // the knob has taken the speed back
bool command(const char *line);
}  // namespace bench_page
