#ifndef OSSM_STATE_NETWORK_H
#define OSSM_STATE_NETWORK_H

#include <Arduino.h>

/**
 * Outcome of the last network job (update check, pairing) so it can be
 * shown on the display and reported over the BLE state characteristic.
 *
 * error codes: "wifi" | "low-memory" | "check-failed" | "install-failed" |
 *              "update-refused" | "pairing-failed" | "rate-limited" |
 *              "replaced" | "refused" | "storage" | "expired" |
 *              "update-undone"
 * lib/ui/src/NetworkErrorText.h has their texts.
 * "update-refused": the offered update is not a signed Research + Desire
 * release for this OSSM. Nothing was downloaded or changed.
 * "update-undone": the last update kept failing here, and the version before
 * it runs again (services/newVersion.h).
 *
 * The code of a pairing window is in ossm/pages/pairing.h.
 */
struct NetworkStatus {
    String error;
    bool isPaired = false;
    // Version the resolver offered; set while waiting in update.available.
    String targetVersion;

    void clearError() { error = ""; }
    void clearUpdate() { targetVersion = ""; }
    void clearPairing() { isPaired = false; }
};

extern NetworkStatus networkStatus;

#endif  // OSSM_STATE_NETWORK_H
