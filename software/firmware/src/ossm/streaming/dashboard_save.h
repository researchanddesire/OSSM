#pragma once

#include "pattern_link.h"

namespace streaming {

// A save the dashboard asked for: what it says about the version, and the
// decision (NotAsked while the save has not looked at the slot).
struct DashboardSave {
    uint32_t revision;
    uint32_t over;
    pattern_link::Verdict verdict = pattern_link::Verdict::NotAsked;
};

}  // namespace streaming
