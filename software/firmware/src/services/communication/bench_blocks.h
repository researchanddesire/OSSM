#pragma once

// Bench only, never merged. Who takes memory for a moment while a drawing
// plays: every block from 1 KB on in a ring (size, task, callers, moment, how
// long it lived), and every block that was alive at the lowest moment. The
// notes are kept in memory the heap doesn't use for data, and are printed only
// when asked for.
//
//   benchblocks on     forgets what it has and begins to note
//   benchblocks off    stops noting
//   benchblocks show   prints what it noted (only while it is off)
bool benchBlocksCommand(const char *command);
