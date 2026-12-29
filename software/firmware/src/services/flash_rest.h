#pragma once

#include "ossm/OSSM.h"
#include "services/communication/remote_request.h"
#include "services/stepper.h"

// A flash write holds up both cores, so it must not fall into a stroke or a
// home. What comes from another device or from the dashboard while the OSSM is
// in use stays in RAM until then.
inline bool restsForFlash() {
    String state;
    OSSM::writeStateName(state);
    return !remote_request::isInUse(state.c_str()) &&
           (stepper == nullptr || !stepper->isRunning());
}
