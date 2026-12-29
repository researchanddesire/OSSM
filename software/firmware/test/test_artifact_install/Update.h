#pragma once

#include <cstddef>
#include <vector>

constexpr int U_FLASH = 0;
constexpr int U_SPIFFS = 100;

// The program slot that an update is written to. Nothing in it counts before
// end() says so.
struct UpdateClass {
    bool accepts = true;        // what begin() answers
    bool noBlock = false;       // begin() finds no memory for its buffer
    std::size_t takes = SIZE_MAX;
    bool ends = true;           // what end() answers

    int begun = 0;
    int aborted = 0;
    int finished = 0;
    std::vector<unsigned char> bytes;

    static constexpr std::size_t BUFFER = 4096;
    std::size_t held = 0;  // of the memory

    bool begin(std::size_t, int) {
        ++begun;
        if (accepts && !noBlock) held = BUFFER;
        return held != 0;
    }
    // As the library has it: it says why, unless it found no memory.
    bool hasError() const { return !accepts; }
    std::size_t write(unsigned char *data, std::size_t size) {
        if (bytes.size() + size > takes) return 0;
        bytes.insert(bytes.end(), data, data + size);
        return size;
    }
    void abort() {
        ++aborted;
        held = 0;
    }
    bool end(bool) {
        ++finished;
        held = 0;
        return ends;
    }
};
extern UpdateClass Update;
