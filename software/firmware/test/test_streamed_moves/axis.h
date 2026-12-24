#pragma once

// The pulse generator as Streaming sees it, one step of time per millisecond.
// It plans 8 ms ahead. A target that comes while it runs is taken over with
// the speed it has, and one that is too close to brake for is overrun and
// approached from behind, as FastAccelStepper does.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>

#include "MotionAxis.h"
#include "drive_guard_logic.h"

class Axis : public MotionAxis {
  public:
    // What the drive guard leaves of the acceleration, put as
    // src/services/motorMotion.cpp puts it.
    float share = 1;
    // How far the carriage ever went past the targets it was given on its way.
    double overrunSteps = 0;

    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return false; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { return true; }
    bool disableOutputs() override { return true; }
    int8_t setSpeedInHz(uint32_t speed) override { wantedTop_ = speed; return 0; }
    int8_t setAcceleration(int32_t acceleration) override {
        asked_ = acceleration;
        wanted_ = drive_guard::accelerationForMove(acceleration, share, moving_, wanted_);
        return 0;
    }
    int8_t setBrakeAcceleration(int32_t acceleration) override { asked_ = wanted_ = acceleration; return 0; }
    uint32_t getAcceleration() override { return asked_; }
    uint32_t getSpeedInMilliHz() override { return wantedTop_ * 1000; }
    void applySpeedAcceleration() override {
        top_ = wantedTop_;
        acceleration_ = wanted_;
    }
    int8_t moveTo(int32_t position, bool) override {
        applySpeedAcceleration();
        // It may still need the way to its old target to brake.
        lowest_ = std::min({planned_, 1.0 * position, speed_ < 0 ? lowest_ : planned_});
        highest_ = std::max({planned_, 1.0 * position, speed_ > 0 ? highest_ : planned_});
        target_ = position;
        stopping_ = false;
        moving_ = moving_ || position != planned();
        return 0;
    }
    int8_t move(int32_t delta, bool blocking) override { return moveTo(planned() + delta, blocking); }
    bool isRunning() override { return moving_ || !ahead_.empty(); }
    int32_t getCurrentPosition() override { return count_; }
    void setCurrentPosition(int32_t position) override { forceStopAndNewPosition(position); }
    void stopMove() override { stopping_ = moving_; }
    void forceStop() override {
        moving_ = stopping_ = false;
        speed_ = 0;
    }
    void forceStopAndNewPosition(int32_t position) override {
        forceStop();
        ahead_.clear();
        planned_ = count_ = position;
    }

    // One millisecond.
    void tick() {
        while (moving_ && ahead_.size() < 8) plan();
        if (ahead_.empty()) return;
        count_ = ahead_.front();
        ahead_.pop_front();
    }

  private:
    int32_t planned() const { return static_cast<int32_t>(std::lround(planned_)); }
    void plan() {
        constexpr double tick = 0.001;
        const double change = acceleration_ * tick;
        const double left = target_ - planned_;
        // The fastest that still brakes in time.
        const double fastest = stopping_ ? 0 : std::min(top_, std::sqrt(change * change + 2 * acceleration_ * std::fabs(left)) - change);
        speed_ += std::clamp(std::copysign(fastest, left) - speed_, -change, change);
        planned_ += speed_ * tick;
        overrunSteps = std::max({overrunSteps, lowest_ - planned_, planned_ - highest_});
        const bool there = std::fabs(target_ - planned_) < 0.5 && std::fabs(speed_) <= 2 * change;
        if (there && !stopping_) planned_ = target_;
        if (stopping_ ? speed_ == 0 : there) forceStop();
        ahead_.push_back(planned());
    }

    uint32_t wantedTop_ = 0;                 // steps and seconds
    int32_t asked_ = 0, wanted_ = 0;
    double top_ = 0, acceleration_ = 0;      // of the running move
    double target_ = 0, planned_ = 0, speed_ = 0;
    double lowest_ = 0, highest_ = 0;
    bool moving_ = false, stopping_ = false;
    std::deque<int32_t> ahead_;  // the count after each of the next milliseconds
    int32_t count_ = 0;
};
