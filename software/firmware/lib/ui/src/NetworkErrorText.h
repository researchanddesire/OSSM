#ifndef UI_NETWORK_ERROR_TEXT_H
#define UI_NETWORK_ERROR_TEXT_H

#include <cstring>

#include "Strings.h"

// What the failed pages of Update and Pairing say for each code of
// NetworkStatus::error (src/ossm/state/network.h).
namespace ui {

    inline const char* networkErrorReason(const char* code) {
        const struct {
            const char* code;
            const char* text;
        } reasons[] = {
            {"wifi", strings::reasonWifi},
            {"low-memory", strings::reasonLowMemory},
            {"check-failed", strings::reasonCheckFailed},
            {"install-failed", strings::reasonInstallFailed},
            {"update-refused", strings::reasonUpdateRefused},
            {"pairing-failed", strings::reasonPairingFailed},
            {"rate-limited", strings::reasonRateLimited},
            {"replaced", strings::reasonReplaced},
            {"refused", strings::reasonRefused},
            {"storage", strings::reasonStorage},
            {"expired", strings::pairingExpiredTitle},
        };
        for (const auto& reason : reasons) {
            if (code != nullptr && strcmp(code, reason.code) == 0) return reason.text;
        }
        return strings::reasonUnknown;
    }

    // What to do about it, or nullptr when the reason says it all.
    inline const char* networkErrorHint(const char* code) {
        if (code == nullptr) return nullptr;
        if (strcmp(code, "rate-limited") == 0) return strings::hintRateLimited;
        if (strcmp(code, "refused") == 0) return strings::hintRefused;
        if (strcmp(code, "storage") == 0) return strings::hintStorage;
        return nullptr;
    }

}  // namespace ui

#endif  // UI_NETWORK_ERROR_TEXT_H
