#pragma once

#include "FastAccelStepper.h"
#include "MotionAxis.h"
#include "drawn_pulse_queue.h"

MotionAxis *initializeMotorMotion(FastAccelStepper *pulseStepper);

// The pulse engine itself, for readers of its counters: the Force Limit and
// the ALT telemetry reader's pulse counter.
FastAccelStepper *getMotorPulseStepper();

// The library still works out pulses for a target. What already waits in its
// queue, a few ms of travel, runs out by itself.
bool motorPulsesPlanned();

// Timed, already acceleration-limited points from an owned pattern curve.
// Retry never advances the player's phase.
drawn_pattern::FrameResult submitPatternFrame(int32_t target, uint64_t revision, uint16_t crossing,
                                           unsigned followingHolds, bool appendSeparateTail = true);
drawn_pattern::Park parkPatternMotion(int32_t target, bool draining);
void stopPatternMotion(uint64_t revision);
