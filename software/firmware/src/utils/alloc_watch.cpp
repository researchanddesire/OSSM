#include "alloc_watch.h"

#include <atomic>
#include <esp_attr.h>
#include <esp_heap_caps.h>

#include "services/heapDiag.h"

namespace {
std::atomic<uint32_t> failed{0};

#ifndef OSSM_HEAP_DIAG_ACTIVE
// In IRAM: an allocation can fail while the flash cache is off.
void IRAM_ATTR onFailedAllocation(size_t, uint32_t, const char *) {
    failed.fetch_add(1, std::memory_order_relaxed);
}
#endif
}  // namespace

void watchFailedAllocations() {
#ifndef OSSM_HEAP_DIAG_ACTIVE
    heap_caps_register_failed_alloc_callback(onFailedAllocation);
#endif
}

void noteFailedAllocation() { failed.fetch_add(1, std::memory_order_relaxed); }

uint32_t failedAllocations() { return failed.load(std::memory_order_relaxed); }
