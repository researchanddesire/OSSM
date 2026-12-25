#pragma once

#include <cstdint>

// The one axis every mode moves: STEP/DIR, with moves and stops that can be
// bound to the owner of a safety revision. Positions count STEP pulses, not
// the servo's encoder.
class MotionAxis {
public:
    virtual ~MotionAxis() = default;
    virtual void setDirectionPin(uint8_t pin, bool highCountsUp = true) = 0;
    virtual bool directionPinHighCountsUp() = 0;
    virtual void setEnablePin(uint8_t pin, bool activeLow = true) = 0;
    virtual void setAutoEnable(bool enabled) = 0;
    // GPIO writes only: the safety service may call these under its lock.
    virtual bool enableOutputs() = 0;
    virtual bool disableOutputs() = 0;
    virtual int8_t setSpeedInHz(uint32_t speed) = 0;
    virtual int8_t setAcceleration(int32_t acceleration) = 0;
    // For the brake that ends a stroke against a body: an axis that softens
    // its moves leaves this one as hard as it is asked for.
    virtual int8_t setBrakeAcceleration(int32_t acceleration) { return setAcceleration(acceleration); }
    virtual uint32_t getAcceleration() = 0;
    virtual uint32_t getSpeedInMilliHz() = 0;
    // The move that runs: the acceleration it was planned with, and how fast
    // it is now. The two above are the settings for the next target.
    virtual uint32_t runningAcceleration() { return getAcceleration(); }
    virtual uint32_t runningSpeedInMilliHz() { return getSpeedInMilliHz(); }
    // Its own brake: where it could begin (the pulses up to there are on their
    // way) and the steps it takes from there, below 0 where the counter goes
    // down.
    struct Brake {
        int32_t from = 0, steps = 0;
    };
    virtual Brake runningBrake() { return {getCurrentPosition(), 0}; }
    virtual void applySpeedAcceleration() = 0;
    virtual int8_t moveTo(int32_t position, bool blocking = false) = 0;
    virtual int8_t moveToForOwner(int32_t position, uint64_t revision,
                                 bool (*validator)(uint64_t), bool blocking = false) {
        return validator != nullptr && !validator(revision) ? -1 : moveTo(position, blocking);
    }
    virtual int8_t move(int32_t delta, bool blocking = false) = 0;
    virtual bool isRunning() = 0;
    virtual int32_t getCurrentPosition() = 0;
    virtual void setCurrentPosition(int32_t position) = 0;
    virtual void stopMove() = 0;
    virtual void stopMoveForOwner(uint64_t revision, bool (*validator)(uint64_t)) {
        if (validator == nullptr || validator(revision)) stopMove();
    }
    virtual void forceStop() = 0;
    virtual void forceStopAndNewPosition(int32_t position) = 0;
};
