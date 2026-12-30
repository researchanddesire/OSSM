#pragma once

// The motor protection as the OSSM ALT is built with it (services/driveGuard.cpp),
// in simulated time and with the servo's readings from the test.

#include <cstdint>

#include "../../src/services/driveGuard.h"

namespace guard {
// A fresh OSSM: 35 C, 24 V, no play.
void begin();
void reading(float tempC, float volts);
// The servo stops answering, for good.
void loseLink();
void runMs(uint32_t ms);
const char *header();
}  // namespace guard
