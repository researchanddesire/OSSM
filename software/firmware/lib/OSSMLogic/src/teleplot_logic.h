#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

// Live telemetry for Teleplot (the VS Code extension): one serial line per
// value, `>name:millis:value`. Teleplot draws a chart per name and ignores
// every other line, so the stream can run next to BELT_TENSION, DRIVELAB
// and RAD_* lines. See docs/teleplot.md.
namespace teleplot {

constexpr uint32_t defaultIntervalMs = 50;
constexpr uint32_t minimumIntervalMs = 30;
constexpr uint32_t maximumIntervalMs = 1000;

struct Command {
    bool on = false;
    uint32_t intervalMs = 0;
};

inline uint32_t clampInterval(uint32_t ms) {
    if (ms < minimumIntervalMs) return minimumIntervalMs;
    if (ms > maximumIntervalMs) return maximumIntervalMs;
    return ms;
}

// `plot` (on, 50 ms), `plot <ms>` (on, 30-1000 ms), `plot off` or `plot 0`
// (off). False for any other line, which is left to the other commands.
inline bool parseCommand(const char *line, Command &out) {
    if (std::strcmp(line, "plot") == 0 || std::strcmp(line, "plot on") == 0) {
        out = {true, defaultIntervalMs};
        return true;
    }
    if (std::strcmp(line, "plot off") == 0) {
        out = {false, 0};
        return true;
    }
    if (std::strncmp(line, "plot ", 5) != 0) return false;
    const char *digit = line + 5;
    if (!*digit) return false;
    uint32_t value = 0;
    for (; *digit; ++digit) {
        if (*digit < '0' || *digit > '9') return false;
        if (value > 100000) return false;
        value = value * 10 + static_cast<uint32_t>(*digit - '0');
    }
    if (value == 0) out = {false, 0};
    else out = {true, clampInterval(value)};
    return true;
}

// Appends `>name:ms:value\n` to `buffer` (NUL-terminated). A value that is
// not finite, or a line that does not fit, is left out. Returns the length.
inline size_t append(char *buffer, size_t size, size_t used, const char *name,
                     uint32_t ms, float value, int decimals) {
    if (used >= size || !std::isfinite(value)) return used;
    const int written = std::snprintf(buffer + used, size - used, ">%s:%lu:%.*f\n", name,
                                      static_cast<unsigned long>(ms), decimals,
                                      static_cast<double>(value));
    if (written < 0 || static_cast<size_t>(written) >= size - used) {
        buffer[used] = '\0';
        return used;
    }
    return used + static_cast<size_t>(written);
}

// Register `reg` from a verbatim FC03 response that starts at register 0
// (address, function, byte count, then big-endian words).
inline uint16_t registerWord(const uint8_t *frame, size_t frameSize, uint8_t reg) {
    const size_t at = 3 + 2 * static_cast<size_t>(reg);
    if (at + 1 >= frameSize) return 0;
    return static_cast<uint16_t>((frame[at] << 8) | frame[at + 1]);
}

}  // namespace teleplot
