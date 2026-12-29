#ifndef OSSM_PAGES_WIFI_H
#define OSSM_PAGES_WIFI_H

namespace pages {

/**
 * Draw the WiFi setup page with QR code and connection status
 * Also starts the WiFi config portal if not connected
 */
void drawWiFi();

/**
 * The same setup page for Pairing and Update when the OSSM has no Wi-Fi:
 * titled with the menu entry and saying that it needs Wi-Fi first.
 */
void drawPairingWiFi();
void drawUpdateWiFi();

/**
 * The setup page while the OSSM tries the network that was saved in the
 * browser, and why it could not join it.
 */
void drawWiFiJoin();

/** The setup page closed by itself because nobody used it. */
void drawWiFiClosed();

/**
 * Whether the Wi-Fi or pairing page now on the screen was opened with the
 * OSSM's own button. A page a remote opened is no leave to change the network
 * of an OSSM that is already set up.
 */
bool setupPageOpenedOnDevice();

/** Called where one of those pages opens, on the task that opens it. */
void noteSetupPageOpened();

}  // namespace pages

#endif  // OSSM_PAGES_WIFI_H
