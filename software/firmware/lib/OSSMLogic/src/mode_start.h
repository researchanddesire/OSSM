#pragma once

// Starting a mode's motion while internal RAM may be too short for its task.
// No hardware dependencies: tested natively (test/test_mode_start).

#include <cstdint>

namespace mode_start {

/// What the screen has to say about the mode that opened.
enum class State : uint8_t {
    Ready,    // nothing: the mode moves when it is asked to
    Waiting,  // no room for its task yet; it is asked for again by itself
    GaveUp,   // no room for its task; the mode has to be opened again
};

/// Creates one of a mode's tasks: at once, then after each pause until
/// `attempts` are used up. `show` hears each change of what there is to say.
template <class Create, class Pause, class Show>
bool start(int attempts, Create create, Pause pause, Show show) {
    show(State::Ready);
    for (int attempt = 0; attempt < attempts; ++attempt) {
        if (attempt == 1) show(State::Waiting);
        if (attempt > 0) pause();
        if (create()) {
            if (attempt > 0) show(State::Ready);
            return true;
        }
    }
    show(State::GaveUp);
    return false;
}

/// Stroke Engine's control task looks at the speed only when it has changed.
/// Two starts have to be asked for without that, or they never happen with the
/// knob left where it is: the first one, because the knob may be up before the
/// task runs, and one that had no task to run on.
class PatternStart {
  public:
    bool due(bool speedChanged) const { return speedChanged || waiting_; }
    State tried(bool hasTask) {
        waiting_ = !hasTask;
        return hasTask ? State::Ready : State::Waiting;
    }

  private:
    bool waiting_ = true;
};

}  // namespace mode_start
