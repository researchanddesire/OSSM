// BENCH ONLY, never part of a release or a pull request.
#pragma once

namespace bench_memory {

// `hog <1000 to 8000>`: no free block of internal RAM is that large any more,
// though nearly as much of it is free as before. `hog off` gives it back, as
// does ten seconds of silence. `hog` tells. `screenbits` prints the picture
// in the display's memory. True if the command was one of these.
bool consoleCommand(const char *command);
void consolePoll();

}  // namespace bench_memory
