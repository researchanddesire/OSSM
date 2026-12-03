#ifndef OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_PAIRING_H

namespace pages {

void checkPairing();
void drawPairingSuccess();
bool isOssmPaired();
void startPairingStatusCheck();
// True once the first pairing-status round after boot has finished, or will
// never run. MQTT's first connection waits for it (services/communication/mqtt.cpp).
bool pairingStatusFirstRoundSettled();
void drawPairingFailed();

}  // namespace pages

#endif  // OSSM_PAGES_PAIRING_H
