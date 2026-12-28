#pragma once

// The key exchange groups a connection to the dashboard or the broker offers,
// in the order offered (researchanddesire/rad-app#3492).
//
// mbedTLS 2.28 offers every curve it was built with, strongest first, so
// secp521r1 leads its list, and the dashboard's hosts take the client's first
// choice. Every update check and download therefore paid for a P-521 key
// exchange, which holds core 0 without a break. Client side of one exchange
// (a key pair and the shared secret), measured on the Test Rig OSSM at 160 MHz
// with Wi-Fi and Bluetooth up (2026-12-19): secp256r1 1.29 s, x25519 1.50 s,
// secp384r1 2.44 s, secp521r1 2.73 s. Together with the checks of the answer
// that kept IDLE0 from running for more than the 5 s task watchdog when a
// RADR started the check.
//
// The list also decides which elliptic-curve keys mbedTLS accepts in a
// server's certificate, so P-384 and P-521 stay in it, after the fast ones.

#include <cstddef>

namespace firmware::tls {

enum class Group { Secp256r1, X25519, Secp384r1, Secp521r1 };

constexpr Group OFFERED_GROUPS[] = {Group::Secp256r1, Group::X25519,
                                    Group::Secp384r1, Group::Secp521r1};
constexpr std::size_t OFFERED_GROUP_COUNT =
    sizeof(OFFERED_GROUPS) / sizeof(OFFERED_GROUPS[0]);

}  // namespace firmware::tls

#if defined(ARDUINO_ARCH_ESP32)

#include <esp_err.h>
#include <mbedtls/ecp.h>
#include <mbedtls/ssl.h>

// Arduino 2 ships its own esp_crt_bundle.h with only its wrapper; the IDF
// symbol is in the pinned SDK's libmbedtls.a either way.
extern "C" esp_err_t esp_crt_bundle_attach(void *conf);
extern "C" esp_err_t arduino_esp_crt_bundle_attach(void *conf);

namespace firmware::tls {

constexpr mbedtls_ecp_group_id mbedtlsGroup(Group group) {
    switch (group) {
        case Group::Secp256r1: return MBEDTLS_ECP_DP_SECP256R1;
        case Group::X25519: return MBEDTLS_ECP_DP_CURVE25519;
        case Group::Secp384r1: return MBEDTLS_ECP_DP_SECP384R1;
        case Group::Secp521r1: return MBEDTLS_ECP_DP_SECP521R1;
    }
    return MBEDTLS_ECP_DP_NONE;
}

static_assert(OFFERED_GROUP_COUNT == 4, "list every offered group below");

// Give this as crt_bundle_attach to esp_http_client or esp-mqtt: the
// certificate bundle, as before, and the group order above.
inline esp_err_t attachBundleFastGroups(void *conf) {
#if defined(FIRMWARE_USE_IDF_CRT_BUNDLE)
    const esp_err_t result = esp_crt_bundle_attach(conf);
#else
    const esp_err_t result = arduino_esp_crt_bundle_attach(conf);
#endif
    // mbedTLS keeps the pointer, so the list outlives every connection.
    static const mbedtls_ecp_group_id groups[] = {
        mbedtlsGroup(OFFERED_GROUPS[0]), mbedtlsGroup(OFFERED_GROUPS[1]),
        mbedtlsGroup(OFFERED_GROUPS[2]), mbedtlsGroup(OFFERED_GROUPS[3]),
        MBEDTLS_ECP_DP_NONE};
    if (conf != nullptr) {
        mbedtls_ssl_conf_curves(static_cast<mbedtls_ssl_config *>(conf), groups);
    }
    return result;
}

}  // namespace firmware::tls

#endif  // ARDUINO_ARCH_ESP32
