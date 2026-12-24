#ifndef OSSM_STATE_NETWORK_H
#define OSSM_STATE_NETWORK_H

#include <Arduino.h>

/**
 * Outcome of the last network job (update check, pairing) so it can be
 * shown on the display and reported over the BLE state characteristic.
 *
 * error codes: "wifi" | "low-memory" | "check-failed" | "install-failed" |
 *              "update-refused" | "pairing-failed"
 * "update-refused": the offered update is not a signed Research + Desire
 * release for this OSSM. Nothing was downloaded or changed.
 */
struct NetworkStatus {
    String error;
    String pairingCode;
    bool isPaired = false;
    // Version the resolver offered; set while waiting in update.available.
    String targetVersion;

    void clearError() { error = ""; }
    void clearUpdate() { targetVersion = ""; }
    void clearPairing() {
        pairingCode = "";
        isPaired = false;
    }
};

extern NetworkStatus networkStatus;

#endif  // OSSM_STATE_NETWORK_H
