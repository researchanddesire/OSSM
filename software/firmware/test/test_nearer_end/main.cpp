#include <unity.h>

#include <cstdint>
#include <initializer_list>

#include "nearer_end_logic.h"

void setUp() {}
void tearDown() {}

using nearer_end::endAt;

namespace {
// 100 steps before the limit, a brake of 1000 that takes `steps`, and one of
// 4000 at most.
nearer_end::End end(int32_t steps, int32_t limit = 600) { return endAt(limit, 500, steps, 1000, 4000); }
}  // namespace

void test_its_own_brake_ends_it_there() {
    for (int32_t steps : {0, 1, 50, 88}) {
        TEST_ASSERT_EQUAL_INT32(600, end(steps).at);
        TEST_ASSERT_EQUAL_UINT32(1000, end(steps).acceleration);
        TEST_ASSERT_FALSE(end(steps).pastLimit);
    }
}

void test_a_harder_brake_ends_it_there_with_a_little_to_spare() {
    for (int32_t steps : {90, 100, 200, 350}) {
        TEST_ASSERT_EQUAL_INT32(600, end(steps).at);
        TEST_ASSERT_FALSE(end(steps).pastLimit);
        TEST_ASSERT_DOUBLE_WITHIN(2, 89, steps * 1000.0 / end(steps).acceleration);
    }
}

void test_too_late_for_the_limit_it_ends_as_soon_as_it_can() {
    TEST_ASSERT_TRUE(end(360).pastLimit);
    TEST_ASSERT_EQUAL_INT32(590, end(360).at);
    TEST_ASSERT_EQUAL_INT32(700, end(800).at);
    for (int32_t limit : {500, 499, 0, -100000}) {
        TEST_ASSERT_TRUE(end(200, limit).pastLimit);
        TEST_ASSERT_EQUAL_INT32(550, end(200, limit).at);
        TEST_ASSERT_EQUAL_UINT32(4000, end(200, limit).acceleration);
    }
}

void test_never_softer_than_its_own() {
    TEST_ASSERT_EQUAL_UINT32(9000, endAt(0, 500, 200, 9000, 4000).acceleration);
    TEST_ASSERT_EQUAL_UINT32(1000000, endAt(100000, 0, 100000, 1000000, 0).acceleration);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_its_own_brake_ends_it_there);
    RUN_TEST(test_a_harder_brake_ends_it_there_with_a_little_to_spare);
    RUN_TEST(test_too_late_for_the_limit_it_ends_as_soon_as_it_can);
    RUN_TEST(test_never_softer_than_its_own);
    return UNITY_END();
}
