#pragma once

// Which builds take a firmware image sent over Bluetooth (RAD BLE's direct
// OTA channel).
//
// Release builds (the `staging` and `main` tracks) never do: a customer's
// OSSM updates only over Wi-Fi from the dashboard, or over USB. No app of ours
// sends an image over Bluetooth. Development builds, which are flashed over
// USB, keep the channel for bench work on the RAD BLE library, and there it
// installs only signed releases. Any other or missing track counts as a
// release build. The RADR decides the same way (its directOtaPolicy.h).
//
// `ota.start` with transport "wifi" is not a transfer: it opens the Update
// page and works on every build.
//
// Pure and allocation-free, so native tests cover it.

namespace direct_ota {

constexpr bool sameText(const char *left, const char *right) {
    for (;; ++left, ++right) {
        if (*left != *right) return false;
        if (*left == '\0') return true;
    }
}

constexpr bool offeredOnTrack(const char *track) {
    return track != nullptr && sameText(track, "development");
}

}  // namespace direct_ota
