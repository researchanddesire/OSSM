#ifndef OSSM_STATE_ERROR_H
#define OSSM_STATE_ERROR_H

#include <Arduino.h>

/**
 * Error state - what the Error page shows
 */
struct ErrorState {
    String message = "";
    // The servo stopped answering through its HAT, or did not answer where an
    // answer was needed. The Error page may then offer to go on without its
    // readings (pages::withoutHatOffered).
    bool motorSilent = false;

    // The only way to change them, so that no offer outlives its error.
    void set(const char *text, bool silent = false) {
        message = text;
        motorSilent = silent;
    }
};

extern ErrorState errorState;

#endif  // OSSM_STATE_ERROR_H
