#pragma once

#include "FastAccelStepper.h"
#include "MotionAxis.h"
#include "drawn_pulse_queue.h"

MotionAxis *initializeMotorMotion(FastAccelStepper *pulseStepper);

// The pulse engine itself, for readers of its counters: the Force Limit and
// the ALT telemetry reader's pulse counter.
FastAccelStepper *getMotorPulseStepper();

// Warm Up Mode's lead limit (services/leadLimit.h): hold the running STEP/DIR
// move at most at `hz` pulses a second; 0 gives the mode its own speed back.
// The speed the mode asked for is never changed. Never blocks.
void setMotorLeadLimitHz(uint32_t hz);
// The pulses are held by that limit, or the next move would be.
bool motorLeadLimited();
// The speed the mode asked for, under the drive guard's ceiling (pulses a
// second; 0 before the first move).
uint32_t motorGuardedSpeedHz();

// The library still works out pulses for a target. What already waits in its
// queue, a few ms of travel, runs out by itself.
bool motorPulsesPlanned();

// Timed, already acceleration-limited points from an owned pattern curve.
// Retry never advances the player's phase.
drawn_pattern::FrameResult submitPatternFrame(int32_t target, uint64_t revision, uint16_t crossing,
                                           unsigned followingHolds, bool appendSeparateTail = true);
drawn_pattern::Park parkPatternMotion(int32_t target, bool draining);
void stopPatternMotion(uint64_t revision);
