#pragma once

#include <cstdint>

// Force Limit ("Warm Up Mode") for machines with an OSSM HAT. The setting is
// settings.force (0-100 %, 100 = off). See lib/OSSMLogic/src/force_limit_logic.h
// for how the ceiling is enforced and what it can and cannot promise.
namespace forceLimit {

// Call once at boot, after motor::begin(). Allocates the reading timer; it
// does not run until a HAT answers.
void begin();

// An OSSM HAT answered, so the motor's load can be read. Without one the
// setting does nothing and Warm Up Mode is not offered. The first true
// answer starts the 5 ms readings (a timer callback, no task of its own).
bool available();

// Multiply the requested speed by this (1 when off or unavailable).
float speedScale();

// True once after the ceiling was passed: the mode that owns the motor ends
// its running stroke (see endStroke) and carries on with the next one, or
// brakes its drawn pattern.
bool takeYield();

// Brake the move that is running within 40 ms (a millimetre or two at
// warm-up speeds). Blocks until stopped, at most 400 ms. Call from the task
// that commands the motor.
void endStroke(uint64_t owner, bool (*validator)(uint64_t));

// A new play session: forget earlier yields and the eased speed.
void restart();

// For a remote's force gauge: the highest recent reading on the Force
// Limit's own 0-100 scale (lib/OSSMLogic/src/force_gauge_logic.h), so it
// meets the setting where the machine backs off. Reading it changes
// nothing. 0 without a HAT.
int loadPercent();

struct Status {
    bool available = false;
    int percent = 100;
    float ceilingAmps = 0;   // 0 when off
    float amps = 0;          // last reading
    float speedScale = 1;
    uint32_t yields = 0;
    uint32_t trims = 0;      // speed trims that let the stroke finish
    bool stale = false;
};
Status status();

}  // namespace forceLimit
