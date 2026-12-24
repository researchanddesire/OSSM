#pragma once

// Bench only, never merged. Stands in for Arduino's Update in installStreamedArtifact(): a release is loaded the way an
// update loads it, checked, and thrown away. It holds the same 4 KB as Update does and writes nothing to the flash.
#include <cstddef>
#include <cstdint>

namespace bench {
struct Thrown {
    bool begin(std::size_t size, int command);
    std::size_t write(std::uint8_t *bytes, std::size_t size);
    void abort();
    bool end(bool);
    // Notes the memory that the next answer may take, and returns it.
    std::size_t room(std::size_t bytes);
};
extern Thrown thrown;
}  // namespace bench
