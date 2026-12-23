#pragma once

// Stand-in for the simulated OSSM (rail.h): the register that sets pins high.

#include <cstdint>

struct RailGpio {
    struct SetHigh { void operator=(uint32_t pins); } out_w1ts;
};
extern RailGpio GPIO;
