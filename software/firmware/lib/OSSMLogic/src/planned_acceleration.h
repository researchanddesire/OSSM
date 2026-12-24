#pragma once

#include <atomic>
#include <cstdint>

// The acceleration of the pulse move that runs. The pulse library reads a move
// up to 4 ms after its target was given. What is set until then still counts
// for that move.
class PlannedAcceleration {
public:
    // The library was told to take the value that is set.
    void moved(uint32_t value) { value_ = value; }
    // The move may have a higher value already. A lower one is left out: then
    // an early stop brakes harder than it has to, and never too late.
    void set(uint32_t value) { if (value > value_) value_ = value; }
    uint32_t value() const { return value_; }

private:
    std::atomic<uint32_t> value_{0};
};
