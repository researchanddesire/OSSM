#pragma once

#include <cstddef>

// Checks on what the dashboard sends back for the pairing page. Pure logic,
// testable on the native platform.
namespace pairing_logic {

// The dashboard issues 6-character codes of capital letters and digits. The
// code is shown on the pairing page, put into the pairing QR code's URL and
// sent over Bluetooth, so anything else is refused.
constexpr std::size_t MIN_PAIRING_CODE_LENGTH = 4;
constexpr std::size_t MAX_PAIRING_CODE_LENGTH = 12;

inline bool isPairingCodeCharacter(const char character) {
    return (character >= 'A' && character <= 'Z') ||
           (character >= '0' && character <= '9');
}

// 4 to 12 characters of [A-Z0-9]. A null pointer (no code, or a code that is
// not a string) is not valid.
inline bool isValidPairingCode(const char *code) {
    if (code == nullptr) return false;
    std::size_t length = 0;
    for (; code[length] != '\0'; ++length) {
        if (length == MAX_PAIRING_CODE_LENGTH) return false;
        if (!isPairingCodeCharacter(code[length])) return false;
    }
    return length >= MIN_PAIRING_CODE_LENGTH;
}

// The ID on the "Already Paired" page, by which support finds this OSSM: the
// last six digits of its MAC address, in capitals and without colons. It only
// names the machine. It proves nothing, and the dashboard pairs nothing on
// the strength of it.
constexpr std::size_t SUPPORT_ID_LENGTH = 6;

inline void supportId(const char *mac, char (&id)[SUPPORT_ID_LENGTH + 1]) {
    std::size_t digits = 0;
    char last[SUPPORT_ID_LENGTH] = {};
    for (const char *c = mac; c != nullptr && *c != '\0'; ++c) {
        const char digit = *c >= 'a' && *c <= 'f' ? static_cast<char>(*c - 'a' + 'A') : *c;
        if (!((digit >= '0' && digit <= '9') || (digit >= 'A' && digit <= 'F'))) continue;
        for (std::size_t i = 1; i < SUPPORT_ID_LENGTH; ++i) last[i - 1] = last[i];
        last[SUPPORT_ID_LENGTH - 1] = digit;
        ++digits;
    }
    // Without a whole address there is no ID to show.
    const bool whole = digits == 12;
    for (std::size_t i = 0; i < SUPPORT_ID_LENGTH; ++i) id[i] = whole ? last[i] : '\0';
    id[SUPPORT_ID_LENGTH] = '\0';
}

}  // namespace pairing_logic
