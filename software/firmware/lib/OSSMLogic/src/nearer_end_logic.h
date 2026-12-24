#pragma once

#include <cstdint>
#include <limits>

// A move is on its way out and may no longer go as far as it was told to. It
// ends at the new limit where a brake can still do that, and otherwise as soon
// as it can. It never gets a softer brake than its own.
namespace nearer_end {

struct End {
    int32_t at = 0;             // where the carriage will stand
    uint32_t acceleration = 0;  // of the brake
    bool pastLimit = false;     // too late for the limit
};

// `from` is where a new brake can begin, and the move's own brake, of `own`,
// takes `ownSteps` from there. The brake gets an eighth more than it needs:
// the pulse library may have gone on by a few milliseconds.
inline End endAt(int32_t limit, int32_t from, int32_t ownSteps, uint32_t own, uint32_t hardest) {
    if (hardest < own) hardest = own;
    if (hardest == 0) hardest = 1;
    const int64_t steps = ownSteps > 0 ? ownSteps : 0;
    const int64_t room = int64_t{limit} - from;
    const int64_t needed = room > 0 ? int64_t{own} * steps * 9 / (room * 8) : std::numeric_limits<int64_t>::max();
    if (needed <= int64_t{own}) return {limit, own, false};
    if (needed <= int64_t{hardest}) return {limit, static_cast<uint32_t>(needed), false};
    return {static_cast<int32_t>(from + steps * own / hardest), hardest, true};
}

}  // namespace nearer_end
