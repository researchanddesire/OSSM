#pragma once

// Starting a mode's motion while internal RAM may be too short for its task.
// No hardware dependencies: tested natively (test/test_mode_start).

#include <cstdint>

namespace mode_start {

/// What the play page has to say about the mode that opened.
enum class State : uint8_t {
    Ready,    // nothing: the mode moves when it is asked to
    Waiting,  // no room for its task yet; it is asked for again by itself
    GaveUp,   // no room for its task; the mode has to be opened again
};

/// Creates a mode's task: at once, then after each pause until `attempts`
/// are used up. `show` is told what to put on the screen.
template <class Create, class Pause, class Show>
bool start(int attempts, Create create, Pause pause, Show show) {
    show(State::Ready);
    for (int attempt = 0; attempt < attempts; ++attempt) {
        if (attempt > 0) {
            show(State::Waiting);
            pause();
        }
        if (create()) {
            show(State::Ready);
            return true;
        }
    }
    show(State::GaveUp);
    return false;
}

/// Stroke Engine's control task looks at the speed only when it has changed.
/// A pattern that could not start has to be asked for again without that:
/// with the knob left where it was, it never started at all.
class PatternStart {
  public:
    bool due(bool speedChanged) const { return speedChanged || waiting_; }
    State tried(bool started) {
        waiting_ = !started;
        return started ? State::Ready : State::Waiting;
    }

  private:
    bool waiting_ = false;
};

}  // namespace mode_start
