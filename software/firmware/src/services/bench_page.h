#pragma once

// Bench only, never merged: how long the playing page's own round takes. It
// reads the Speed knob and the app's Speed once a round, so a new Speed waits
// for the next one. And what its top line said, since that line takes turns
// with what the drive guard has to say.
//
//   benchpage reset   starts at zero
//   benchpage         prints RAD_BENCH_PAGE {...}, the figures since then;
//                     stack_free is the least the page's task ever had left
//   benchpage top     prints RAD_BENCH_TOP {...}, the last top lines drawn and
//                     when (ms since the start of the firmware)
//   benchheat 78 3    a motor of 78 C and 3 % of the top speed for a hot one,
//                     both only pretended: a drawing can get slower by it and
//                     nothing can get faster. Answers with the line of `guard`
//   benchheat off     the real reading and the usual limits again
void benchPageRound();
void benchPageTop(const char *text);
bool benchPageCommand(const char *command);
