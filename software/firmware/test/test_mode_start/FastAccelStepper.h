#pragma once

#include <cstdint>

// The stroke engine only passes these calls on (FastAccelStepperAxis.h). The
// test drives it through a MotionAxis of its own.
class FastAccelStepper {
  public:
    void setDirectionPin(uint8_t, bool) {}
    bool directionPinHighCountsUp() { return true; }
    void setEnablePin(uint8_t, bool) {}
    void setAutoEnable(bool) {}
    bool enableOutputs() { return true; }
    bool disableOutputs() { return true; }
    int8_t setSpeedInHz(uint32_t) { return 0; }
    int8_t setAcceleration(int32_t) { return 0; }
    uint32_t getAcceleration() { return 0; }
    uint32_t getSpeedInMilliHz() { return 0; }
    void applySpeedAcceleration() {}
    int8_t moveTo(int32_t, bool) { return 0; }
    int8_t move(int32_t, bool) { return 0; }
    bool isRunning() { return false; }
    int32_t getCurrentPosition() { return 0; }
    void setCurrentPosition(int32_t) {}
    void stopMove() {}
    void forceStop() {}
    void forceStopAndNewPosition(int32_t) {}
};
