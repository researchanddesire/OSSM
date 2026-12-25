#pragma once

// Bench only, never merged: how long the playing page's own round takes. It
// reads the Speed knob and the app's Speed once a round, so a new Speed waits
// for the next one.
//
//   benchpage reset   starts at zero
//   benchpage         prints RAD_BENCH_PAGE {...}, the figures since then
void benchPageRound();
bool benchPageCommand(const char *command);
