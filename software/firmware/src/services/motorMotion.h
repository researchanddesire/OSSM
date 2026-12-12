#pragma once

#include "FastAccelStepper.h"
#include "MotionAxis.h"
#include "drawn_pulse_queue.h"

MotionAxis *initializeMotorMotion(FastAccelStepper *pulseStepper);

// True once the serial backend was selected. Unlike motorMotionUsesSerial()
// this never selects it, so the safety observer may call it at any time.
bool motorMotionSerialLatched();

// Raw pulse engine for the ALT telemetry reader's PCNT observer.
FastAccelStepper *getMotorPulseStepper();

// Warm Up Mode's lead limit (services/leadLimit.h): hold the running STEP/DIR
// move at most at `hz` pulses a second; 0 gives the mode its own speed back.
// The speed the mode asked for is never changed. Never blocks.
void setMotorLeadLimitHz(uint32_t hz);
// The speed the mode asked for, under the drive guard's ceiling (pulses a
// second; 0 before the first move).
uint32_t motorGuardedSpeedHz();

// Timed, already acceleration-limited points from an owned pattern curve.
// Retry never advances the player's phase. The serial backend enforces
// feedback, following distance, verified drive limits and absolute bounds.
drawn_pattern::FrameResult submitPatternFrame(int32_t target, uint64_t revision, bool serial, uint16_t crossing, unsigned followingHolds,
                                           bool appendSeparateTail = true);
drawn_pattern::Park parkPatternMotion(uint64_t revision, int32_t target, bool draining);
void stopPatternMotion(uint64_t revision);
