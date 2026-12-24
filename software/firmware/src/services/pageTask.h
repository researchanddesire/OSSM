#pragma once

#include <Arduino.h>

#include <atomic>
#include <optional>

// The task behind a page that is on screen while the machine may move. Besides
// drawing, it reads the speed knob.
//
// The state machine opens such a page inside an action, with its lock held: a
// long press, a menu request and the stop after a lost connection wait until
// the action returns. So open() asks for the task once and never waits. If
// there is no memory for it, the header bar's task, which always runs, asks
// again ten times a second until the page is there or another page has taken
// the screen.
class PageTask {
  public:
    constexpr PageTask(TaskFunction_t run, const char *name, uint32_t stackBytes,
                       TaskHandle_t *handle, BaseType_t core)
        : run_(run), name_(name), stackBytes_(stackBytes), handle_(handle), core_(core) {}

    // From an action of the state machine.
    void open();

    // From the header bar's task. Says on the screen what is missing.
    void askAgain();

    // The claim (services/display.h) the page draws under. The task gets this
    // object as its parameter.
    uint32_t screen() const { return screen_; }

  private:
    bool create();

    const TaskFunction_t run_;
    const char *const name_;
    const uint32_t stackBytes_;
    TaskHandle_t *const handle_;
    const BaseType_t core_;
    std::atomic<uint32_t> screen_{0};
    std::atomic<bool> missing_{false};
};

// The speed a page writes. Only the pages read the knob and turn an app's value
// into the speed, so nobody does while one is missing. What was asked for in
// the meantime must not start or speed up the machine by itself when the
// memory comes back, minutes later perhaps. The speed then only falls, on this
// page and the next ones of the mode, until it is asked for anew: the knob has
// been at zero. While an app sets the speed alone, the knob does not count, and
// the app has to send another value.
class PageSpeed {
  public:
    explicit PageSpeed(uint32_t screen) : screen_(screen) {}

    // `asked` by the knob and the app together, with the knob at `knob`, before
    // the Force Limit's hold: that one ends by itself.
    float use(float asked, float knob);

    // What the person has to do before the speed can rise; empty: nothing.
    const char *hint() const { return hint_; }

  private:
    const uint32_t screen_;
    uint32_t since_ = 0;
    std::optional<float> waiting_;  // the app's value when this page came
    const char *hint_ = nullptr;
};
