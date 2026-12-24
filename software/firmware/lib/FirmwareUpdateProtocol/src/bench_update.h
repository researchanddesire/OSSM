#pragma once

// Bench only, never merged. Stands in for Arduino's Update in installStreamedArtifact(): a release is loaded the way an
// update loads it, checked, and thrown away. It holds the same 4 KB as Update does and writes nothing to the flash.
// After the command `write` the next load goes through the real Update into the second program slot, but never through
// Update.end(): that would set the start record. The slot can't start, because Update keeps its first 16 bytes back.
#include <cstddef>
#include <cstdint>

namespace bench {
inline bool rests = true;  // the idle task's breaks while a connection opens
inline std::size_t floorBytes = 0;  // the free memory a load has to see before it opens its connection
inline std::size_t keepBytes = SIZE_MAX;  // the free memory that a part has to leave, or as the firmware sets it
inline std::size_t keep(std::size_t usual) { return keepBytes == SIZE_MAX ? usual : keepBytes; }
struct Thrown {
    bool begin(std::size_t size, int command);
    std::size_t write(std::uint8_t *bytes, std::size_t size);
    void abort();
    bool end(bool);
    // Notes the memory that the next answer may take, and returns it.
    std::size_t room(std::size_t bytes);
};
extern Thrown thrown;
// Every look at the memory before a connection opens: notes it, and passes the firmware's own answer on.
bool mayOpen(std::size_t free, std::size_t largest, bool may);
}  // namespace bench
