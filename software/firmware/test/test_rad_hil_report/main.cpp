#include <unity.h>

#include <cstdint>
#include <cstring>

// The native environment builds no application sources; this header is pure.
#include "../../src/services/radHilReport.h"

using rad_hil::isBenchSsidDigest;
using rad_hil::kBenchSsidSha256;
using rad_hil::reportedAddress;
using rad_hil::usableStationAddress;

void setUp() {}
void tearDown() {}

namespace {

// SHA-256 of the empty name and of the remote's own setup network.
constexpr uint8_t kEmptySha256[32] = {
    0xe3, 0xb0, 0xc4, 0x42, 0x98, 0xfc, 0x1c, 0x14, 0x9a, 0xfb, 0xf4,
    0xc8, 0x99, 0x6f, 0xb9, 0x24, 0x27, 0xae, 0x41, 0xe4, 0x64, 0x9b,
    0x93, 0x4c, 0xa4, 0x95, 0x99, 0x1b, 0x78, 0x52, 0xb8, 0x55};
constexpr uint8_t kSetupNetworkSha256[32] = {
    0x0c, 0xdb, 0x61, 0xd8, 0x83, 0x95, 0x27, 0xff, 0x5b, 0x59, 0x75,
    0xa8, 0x29, 0x58, 0x55, 0x0a, 0x36, 0x61, 0x78, 0xf0, 0x8b, 0xc7,
    0x7d, 0xf1, 0x27, 0x48, 0xbb, 0x11, 0xa0, 0xc9, 0x79, 0x0c};

}  // namespace

void test_bench_digest_matches_itself() {
    uint8_t digest[32];
    std::memcpy(digest, kBenchSsidSha256, sizeof(digest));
    TEST_ASSERT_TRUE(isBenchSsidDigest(digest));
}

void test_other_networks_are_not_the_bench() {
    TEST_ASSERT_FALSE(isBenchSsidDigest(kEmptySha256));
    TEST_ASSERT_FALSE(isBenchSsidDigest(kSetupNetworkSha256));
    TEST_ASSERT_FALSE(isBenchSsidDigest(nullptr));
}

void test_every_digest_byte_counts() {
    for (std::size_t index = 0; index < sizeof(kBenchSsidSha256); ++index) {
        for (uint8_t bit = 1; bit != 0; bit = static_cast<uint8_t>(bit << 1)) {
            uint8_t digest[32];
            std::memcpy(digest, kBenchSsidSha256, sizeof(digest));
            digest[index] ^= bit;
            TEST_ASSERT_FALSE_MESSAGE(isBenchSsidDigest(digest),
                                      "a changed digest still matched");
        }
    }
}

void test_lan_addresses_are_usable() {
    TEST_ASSERT_TRUE(usableStationAddress(192, 168, 1, 10));
    TEST_ASSERT_TRUE(usableStationAddress(10, 0, 0, 4));
    TEST_ASSERT_TRUE(usableStationAddress(172, 16, 0, 1));
    TEST_ASSERT_TRUE(usableStationAddress(169, 253, 1, 1));
    TEST_ASSERT_TRUE(usableStationAddress(223, 255, 255, 254));
    TEST_ASSERT_TRUE(usableStationAddress(0, 0, 0, 1));
}

// The same addresses the rig refuses (monitor.py): unspecified, loopback,
// multicast, link-local and broadcast.
void test_addresses_the_rig_refuses_are_not_usable() {
    TEST_ASSERT_FALSE(usableStationAddress(0, 0, 0, 0));
    TEST_ASSERT_FALSE(usableStationAddress(127, 0, 0, 1));
    TEST_ASSERT_FALSE(usableStationAddress(127, 255, 255, 254));
    TEST_ASSERT_FALSE(usableStationAddress(224, 0, 0, 1));
    TEST_ASSERT_FALSE(usableStationAddress(239, 255, 255, 250));
    TEST_ASSERT_FALSE(usableStationAddress(169, 254, 3, 7));
    TEST_ASSERT_FALSE(usableStationAddress(255, 255, 255, 255));
}

void test_reported_address_never_is_the_real_one() {
    TEST_ASSERT_EQUAL_STRING("192.0.2.1", reportedAddress(true));
    TEST_ASSERT_EQUAL_STRING("0.0.0.0", reportedAddress(false));
    // The placeholder itself passes the rig's check; 0.0.0.0 does not.
    TEST_ASSERT_TRUE(usableStationAddress(192, 0, 2, 1));
    TEST_ASSERT_FALSE(usableStationAddress(0, 0, 0, 0));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_bench_digest_matches_itself);
    RUN_TEST(test_other_networks_are_not_the_bench);
    RUN_TEST(test_every_digest_byte_counts);
    RUN_TEST(test_lan_addresses_are_usable);
    RUN_TEST(test_addresses_the_rig_refuses_are_not_usable);
    RUN_TEST(test_reported_address_never_is_the_real_one);
    return UNITY_END();
}
