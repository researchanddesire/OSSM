#include <unity.h>

#include "TlsGroups.h"

using firmware::tls::Group;
using firmware::tls::OFFERED_GROUP_COUNT;
using firmware::tls::OFFERED_GROUPS;

namespace {

std::size_t positionOf(Group group) {
    for (std::size_t i = 0; i < OFFERED_GROUP_COUNT; ++i)
        if (OFFERED_GROUPS[i] == group) return i;
    return OFFERED_GROUP_COUNT;
}

}  // namespace

void setUp() {}
void tearDown() {}

// The dashboard takes the client's first choice: P-256 is the quickest key
// exchange on the ESP32 (1.29 s against 2.73 s for P-521 at 160 MHz).
void test_p256_is_offered_first() {
    TEST_ASSERT_TRUE(OFFERED_GROUP_COUNT > 0);
    TEST_ASSERT_TRUE(OFFERED_GROUPS[0] == Group::Secp256r1);
}

void test_the_slow_groups_come_after_the_fast_ones() {
    TEST_ASSERT_TRUE(positionOf(Group::Secp256r1) < positionOf(Group::Secp384r1));
    TEST_ASSERT_TRUE(positionOf(Group::X25519) < positionOf(Group::Secp384r1));
    TEST_ASSERT_TRUE(positionOf(Group::Secp384r1) < positionOf(Group::Secp521r1));
}

// The list also decides which EC keys a server certificate may carry, so the
// slow groups stay offered.
void test_every_group_is_still_offered() {
    TEST_ASSERT_TRUE(positionOf(Group::Secp256r1) < OFFERED_GROUP_COUNT);
    TEST_ASSERT_TRUE(positionOf(Group::X25519) < OFFERED_GROUP_COUNT);
    TEST_ASSERT_TRUE(positionOf(Group::Secp384r1) < OFFERED_GROUP_COUNT);
    TEST_ASSERT_TRUE(positionOf(Group::Secp521r1) < OFFERED_GROUP_COUNT);
}

void test_no_group_is_offered_twice() {
    for (std::size_t i = 0; i < OFFERED_GROUP_COUNT; ++i)
        for (std::size_t j = i + 1; j < OFFERED_GROUP_COUNT; ++j)
            TEST_ASSERT_FALSE(OFFERED_GROUPS[i] == OFFERED_GROUPS[j]);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_p256_is_offered_first);
    RUN_TEST(test_the_slow_groups_come_after_the_fast_ones);
    RUN_TEST(test_every_group_is_still_offered);
    RUN_TEST(test_no_group_is_offered_twice);
    return UNITY_END();
}
