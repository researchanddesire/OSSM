// Which builds take a firmware image over Bluetooth
// (src/services/direct_ota_policy.h): development builds only.
#include <unity.h>

#include <initializer_list>

#include "services/direct_ota_policy.h"

using direct_ota::offeredOnTrack;

// The decision is constexpr, so the release tracks are pinned at compile time.
static_assert(!offeredOnTrack("main"), "production builds take no image");
static_assert(!offeredOnTrack("staging"), "staging builds take no image");
static_assert(offeredOnTrack("development"), "bench builds keep the channel");

void setUp() {}
void tearDown() {}

void test_release_builds_take_no_image() {
    TEST_ASSERT_FALSE(offeredOnTrack("main"));
    TEST_ASSERT_FALSE(offeredOnTrack("staging"));
}

void test_development_builds_keep_the_channel() {
    TEST_ASSERT_TRUE(offeredOnTrack("development"));
}

void test_an_unknown_track_counts_as_a_release_build() {
    for (const char *track :
         {"", "dev", "Development", "development ", "developmen", "test"}) {
        TEST_ASSERT_FALSE_MESSAGE(offeredOnTrack(track), track);
    }
    TEST_ASSERT_FALSE(offeredOnTrack(nullptr));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_release_builds_take_no_image);
    RUN_TEST(test_development_builds_keep_the_channel);
    RUN_TEST(test_an_unknown_track_counts_as_a_release_build);
    return UNITY_END();
}
