#ifndef OSSM_HOMED_MODE_NOTE_H
#define OSSM_HOMED_MODE_NOTE_H

#include <atomic>

// A mode chosen on the OSSM's own button that had to home first (#3456).
// Homing always ends in the menu, and a mode needs an explicit request after
// it. The note lets the menu say so once ("Homing done", the mode's name,
// "Click to start") instead of the plain list, so the second choice is no
// longer a guess.
namespace homed_mode_note {

constexpr int none = -1;

class Note {
   public:
    // A mode request found the machine not homed. Only a choice made on the
    // OSSM's own button is noted; any other request clears the note.
    void request(int mode, bool onDevice) { mode_.store(onDevice ? mode : none); }

    // The menu opens. Returns the mode to name, or none, and clears the note
    // either way, so it is used once. The page is for a homing that completed
    // while the menu still highlights the mode that asked: a stopped or failed
    // homing, or another entry highlighted, gives the plain menu.
    int take(bool homed, int highlighted) {
        const int mode = mode_.exchange(none);
        return homed && mode != none && mode == highlighted ? mode : none;
    }

   private:
    std::atomic<int> mode_{none};
};

}  // namespace homed_mode_note

#endif  // OSSM_HOMED_MODE_NOTE_H
