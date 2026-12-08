#pragma once

#include <cstddef>
#include <cstdint>

// Internal-RAM budget for TLS work. Pure logic, tested on the native
// platform; the firmware supplies the heap readings, the tasks and the logs.
namespace tls_budget {

enum class Verdict : uint8_t {
    Ok,
    BlockTooSmall,  // no contiguous block big enough for the handshake buffers
    HeapTooLow,     // a background job would take the heap down to nothing
};

// A foreground job (the pairing page, an update) has paused MQTT and owns the
// screen: it only needs the contiguous block, and a refusal is shown to the
// user. A background job runs beside MQTT and Bluetooth with nobody watching.
// It must also leave the rest of the firmware its small allocations, so it
// needs `minFreeBackground` free in total; otherwise it is skipped, never
// attempted.
//
// Why: on 1.0.77 the background pairing-status handshake started with 16 KB
// free and ran internal RAM down to a few hundred bytes on almost every boot
// (lowest readings 56 to 560 bytes on the Test Rig, 2026-12-08). It failed
// anyway, and a String that could not be allocated in the RAD BLE snapshot
// refresh during that window crashed the processor.
inline Verdict check(size_t freeBytes, size_t largestBlock, bool foreground,
                     size_t minLargestBlock, size_t minFreeBackground) {
    if (largestBlock < minLargestBlock) return Verdict::BlockTooSmall;
    if (!foreground && freeBytes < minFreeBackground) return Verdict::HeapTooLow;
    return Verdict::Ok;
}

// Whether a background worker may be created at all: its stack must fit in
// one block, and the job's own budget must still be free once it has it.
inline bool workerFits(size_t freeBytes, size_t largestBlock, size_t stackBytes,
                       size_t minFreeBackground) {
    if (largestBlock < stackBytes) return false;
    return freeBytes >= stackBytes && freeBytes - stackBytes >= minFreeBackground;
}

}  // namespace tls_budget
