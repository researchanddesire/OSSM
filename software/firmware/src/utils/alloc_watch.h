#pragma once

#include <cstdint>

// Counts the allocations the heap could not serve, in any task. A network job
// compares the number before and after: when it grew, memory is why the job
// failed, whatever the request itself reports (utils/tls_session.hpp).

// Once, at boot.
void watchFailedAllocations();
// For the heap diagnostics build, whose own hook takes the place of this one.
void noteFailedAllocation();
uint32_t failedAllocations();
