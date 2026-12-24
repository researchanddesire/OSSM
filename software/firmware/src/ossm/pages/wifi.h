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

/** The setup page closed by itself because nobody used it. */
void drawWiFiClosed();

}  // namespace pages

#endif  // OSSM_PAGES_WIFI_H
