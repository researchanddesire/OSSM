#ifndef OSSM_STATE_ERROR_H
#define OSSM_STATE_ERROR_H

#include <Arduino.h>

/**
 * Error state - tracks current error message
 */
struct ErrorState {
    String message = "";
    // The error came from the RS485 link (HAT feedback, drive alarm, serial
    // guard). Its page then offers a restart without RS485 on a press.
    bool rs485 = false;
};

extern ErrorState errorState;

#endif  // OSSM_STATE_ERROR_H
