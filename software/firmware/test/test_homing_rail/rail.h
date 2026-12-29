#pragma once

// A simulated OSSM for the real homing code: src/ossm/homing/homing.cpp with
// src/services/motorSafety.cpp and motorFeedback.cpp (real_*.cpp). It stands in
// for what they use of the board: tasks and time, the pulse generator, a
// 57AIM30 that keeps its STEP target whatever the enable pin does, its
// readings through an OSSM HAT, and a carriage between two stops.
//
// Not in it: a belt that skips, and the servo's own lag. A servo whose target
// is far behind a stop keeps the whole way in mind and raises no alarm. Its
// manual has that way as a signed 32-bit count (registers 0x0C and 0x0D); on a
// machine it was only seen up to 21 mm.

#include <cstdint>
#include <functional>
#include <string>

namespace rail {

struct Stop {
    // Positions count as the native steps do: retracting is up.
    double atMm;
    // What a full press on it reads: percent above rest on the board's own
    // sensor (homing's limit is 6), and amps on the servo's (1.2).
    double boardPercent = 40;
    double servoAmps = 2.8;
    // How much of that shows after so many milliseconds of pressing. Not set:
    // all of it, all the time.
    std::function<double(double pressingMs)> shows;
};

// A stretch of rail that runs stiffly.
struct Stiff {
    double fromMm = 0, toMm = 0;
    double boardPercent = 0;
    // What the servo still draws there once it stands, held by the friction.
    double atRestPercent = 0;
};

struct Ossm {
    // The carriage starts at 0, where a home leaves it.
    Stop home{8.4}, far{-172.4};
    double carriageMm = 0;
    double targetMm = 0;  // the servo's
    // How soon a servo that can't get to its target pushes with all it has,
    // however near that is. 0: only a target far enough behind a stop does.
    double windUpMs = 0;

    bool motorPowered = true;
    // A spot this often along the rail that brakes a carriage at seek speed
    // and that a slow one slides over. 0: none.
    double roughEveryMm = 0;
    Stiff stiff;  // at any speed

    bool hat = false;
    bool sharedBus = false;  // another master on the servo's bus
    bool servoAnswers = true;
    uint16_t alarm = 0;

    // What happened, for the tests.
    double fastestArrivalMmS = 0;  // at a stop
    double longestPressMs = 0;     // on a stop, without a break
    long sensorReads = 0;          // conversions of the board's current sensor
    // A home has said that the rod may move, and it still stood then, with the
    // motor off.
    bool mayMove = false, stoodUntilThen = false;

    double pressMm() const;  // how far the target lies behind a stop
};
extern Ossm ossm;

// What machine.h would show: "homing", "menu", or "error" (then errorState has
// the text).
extern std::string state;

// Tasks take turns: exactly one runs, and time moves only while all wait.
double nowMs();
void startTask(std::function<void()> body);
void waitMs(uint32_t ms);
struct TaskEnds {};  // thrown to end a task
// Runs `first` as a task, and ends all others when it is done.
void run(std::function<void()> first);

// What homing knows about its machine is gone, as after a restart.
void forgetWeakStops();

}  // namespace rail
