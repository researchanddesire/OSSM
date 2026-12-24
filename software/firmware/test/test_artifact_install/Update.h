#pragma once

#include <cstddef>
#include <vector>

constexpr int U_FLASH = 0;
constexpr int U_SPIFFS = 100;

// The program slot that an update is written to. Nothing in it counts before
// end() says so.
struct UpdateClass {
    bool accepts = true;        // what begin() answers
    std::size_t takes = SIZE_MAX;

    int begun = 0;
    int aborted = 0;
    int finished = 0;
    std::vector<unsigned char> bytes;

    bool begin(std::size_t, int) {
        ++begun;
        return accepts;
    }
    std::size_t write(unsigned char *data, std::size_t size) {
        if (bytes.size() + size > takes) return 0;
        bytes.insert(bytes.end(), data, data + size);
        return size;
    }
    void abort() { ++aborted; }
    bool end(bool) {
        ++finished;
        return true;
    }
};
extern UpdateClass Update;
