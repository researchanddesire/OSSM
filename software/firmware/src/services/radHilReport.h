#pragma once

#include <cstddef>
#include <cstdint>

// What the staging-only hardware observer (radHil.cpp) and the OSSM_HEALTH line
// of every build (ossmHealthProtocol.h) report about the network. Plain logic
// so test/test_rad_hil_report runs it on the host.
namespace rad_hil {

// SHA-256 of the bench network's name (SSID bytes, no terminator). The
// observer says whether the unit is on the bench network without the name
// being in the source or the logs. After a change of bench network, replace
// it with the output of: printf %s '<SSID>' | sha256sum
inline constexpr uint8_t kBenchSsidSha256[32] = {
    0xa1, 0x6f, 0xdd, 0x2f, 0xe5, 0x43, 0x83, 0x03, 0xdb, 0x01, 0x3a,
    0x36, 0xbc, 0xc8, 0xb1, 0x15, 0xbe, 0x4f, 0x89, 0xa2, 0x40, 0x75,
    0x9f, 0x94, 0xe1, 0x35, 0xb1, 0x6c, 0x4e, 0x5b, 0x35, 0x88};

inline bool isBenchSsidDigest(const uint8_t digest[32]) {
    if (digest == nullptr) return false;
    uint8_t difference = 0;
    for (std::size_t i = 0; i < sizeof(kBenchSsidSha256); ++i)
        difference |= digest[i] ^ kBenchSsidSha256[i];
    return difference == 0;
}

// The rig checks only that the station holds a usable IPv4 address: not
// 0.0.0.0, loopback, multicast, link-local or the broadcast address.
inline bool usableStationAddress(uint8_t a, uint8_t b, uint8_t c, uint8_t d) {
    if (a == 0 && b == 0 && c == 0 && d == 0) return false;
    if (a == 255 && b == 255 && c == 255 && d == 255) return false;
    if (a == 127) return false;
    if ((a & 0xF0) == 0xE0) return false;  // 224.0.0.0/4
    if (a == 169 && b == 254) return false;
    return true;
}

// The "ip" field of both. The address itself stays off the log: a usable
// one is reported as 192.0.2.1 (TEST-NET-1, RFC 5737, never a real host),
// none as 0.0.0.0. The rig accepts the first and refuses the second, as it
// did with the real address.
inline const char *reportedAddress(bool usable) {
    return usable ? "192.0.2.1" : "0.0.0.0";
}

}  // namespace rad_hil
