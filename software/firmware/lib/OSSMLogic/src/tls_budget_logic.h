#pragma once

#include <atomic>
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

// The broker's own handshake is TLS work beside Bluetooth too, and nothing
// budgeted it: the client connected whenever it was started and tried again
// every 10 s. With a remote driving Stroke Engine on a machine with an OSSM
// HAT, five attempts in a row failed for lack of RAM and the first took
// internal RAM down to 384 bytes (Test Rig Thailand, 2026-12-09). An attempt
// is made only when it fits; otherwise the client waits and the firmware
// looks again.
inline bool brokerFits(size_t freeBytes, size_t largestBlock, size_t minFree,
                       size_t minLargestBlock) {
    return largestBlock >= minLargestBlock && freeBytes >= minFree;
}

// Who holds MQTT paused for TLS work. A state-machine action pauses MQTT
// before it creates its TLS task (the task's stack needs the heap MQTT
// holds) and the task's session takes that pause over. Every job holds a
// pause of its own, so one job ending cannot bring MQTT back under another
// that is still in its handshake: with a single shared flag, a pairing task
// that was still winding down released the pause an update check had just
// started under.
class PauseHandoff {
   public:
    // A pause taken for a task about to be created. True when no TLS job
    // held MQTT paused before it.
    bool offer() {
        offered_.fetch_add(1);
        return held_.fetch_add(1) == 0;
    }
    // A job starts, or a task could not be created: takes over one offered
    // pause. False when there is none to take.
    bool adopt() {
        int offered = offered_.load();
        while (offered > 0) {
            if (offered_.compare_exchange_weak(offered, offered - 1)) return true;
        }
        return false;
    }
    // A job that found nothing to adopt takes a pause of its own. True when
    // no TLS job held MQTT paused before it.
    bool own() { return held_.fetch_add(1) == 0; }
    // A job's pause ends.
    void release() { held_.fetch_sub(1); }
    bool any() const { return held_.load() > 0; }

   private:
    std::atomic<int> offered_{0};
    std::atomic<int> held_{0};
};

}  // namespace tls_budget
