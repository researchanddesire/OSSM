#include <unity.h>

#include "advertising_watch.h"
#include "tls_budget_logic.h"

using tls_budget::Verdict;

static const size_t kBlock = 8 * 1024;
static const size_t kBackground = 43 * 1024;
static const size_t kStack = 9216;

void setUp() {}
void tearDown() {}

void test_foreground_job_needs_only_the_block() {
    // The pairing page with MQTT paused: plenty in one block, little else.
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(20000, 16000, true, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::BlockTooSmall ==
                     tls_budget::check(60000, kBlock - 1, true, kBlock, kBackground));
}

void test_background_job_is_skipped_below_its_budget() {
    // Test Rig, 1.0.77, a remote connected: 16,440 B free and an 8,704 B
    // block after the worker was created. The block alone used to pass.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(16440, 8704, false, kBlock, kBackground));
    // Beside the created MQTT client and beside a connected one.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(29420, 20000, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(24288, 14000, false, kBlock, kBackground));
}

void test_background_job_runs_with_its_budget() {
    // No MQTT client yet, no remote connected.
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(46484, 24576, false, kBlock, kBackground));
    // What the first budget (38 KB) let through: it ended with 2 to 5 KB free.
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(39992, 24576, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(kBackground, kBlock, false, kBlock, kBackground));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(kBackground - 1, kBlock, false, kBlock, kBackground));
}

void test_block_is_checked_before_the_total() {
    TEST_ASSERT_TRUE(Verdict::BlockTooSmall ==
                     tls_budget::check(1000, 500, false, kBlock, kBackground));
}

void test_worker_needs_its_stack_in_one_block_and_the_budget_after_it() {
    TEST_ASSERT_TRUE(tls_budget::workerFits(kStack + kBackground, kStack, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(kStack + kBackground - 1, 30000, kStack, kBackground));
    // Enough in total, but in pieces: the stack cannot be allocated.
    TEST_ASSERT_FALSE(tls_budget::workerFits(80000, kStack - 1, kStack, kBackground));
    // Seen on the rigs with MQTT connected: the round used to retry for ever.
    TEST_ASSERT_FALSE(tls_budget::workerFits(24300, 9216, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(32152, 24576, kStack, kBackground));
    // Measured before round 1 with no remote and no MQTT client yet: fits
    // without an OSSM HAT, does not fit with one.
    TEST_ASSERT_TRUE(tls_budget::workerFits(55704, 24576, kStack, kBackground));
    TEST_ASSERT_TRUE(tls_budget::workerFits(54536, 24576, kStack, kBackground));
    TEST_ASSERT_FALSE(tls_budget::workerFits(49808, 24576, kStack, kBackground));
    // Less free than the stack itself must not wrap around.
    TEST_ASSERT_FALSE(tls_budget::workerFits(1000, 900, kStack, 0));
}

void test_advertising_is_left_alone_while_it_runs_or_a_central_is_connected() {
    advertising_watch::Watch watch(1500, 3000);
    for (uint32_t now = 0; now < 20000; now += 200) {
        TEST_ASSERT_FALSE(watch.due(0, true, now));
        TEST_ASSERT_FALSE(watch.due(1, false, now));
    }
    TEST_ASSERT_EQUAL_UINT32(0, watch.starts());
}

void test_advertising_starts_again_after_the_grace_time() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, true, 1000));
    TEST_ASSERT_FALSE(watch.due(0, false, 1200));  // first seen off
    TEST_ASSERT_FALSE(watch.due(0, false, 2600));
    TEST_ASSERT_TRUE(watch.due(0, false, 2700));   // 1.5 s later
    TEST_ASSERT_EQUAL_UINT32(1, watch.starts());
}

void test_a_start_that_did_not_help_is_repeated() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0));
    TEST_ASSERT_TRUE(watch.due(0, false, 1500));
    TEST_ASSERT_FALSE(watch.due(0, false, 1700));
    TEST_ASSERT_FALSE(watch.due(0, false, 4400));
    TEST_ASSERT_TRUE(watch.due(0, false, 4500));
    TEST_ASSERT_TRUE(watch.due(0, false, 7500));
    TEST_ASSERT_EQUAL_UINT32(3, watch.starts());
}

void test_a_connection_being_set_up_resets_the_grace_time() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0));      // radio accepted a central
    TEST_ASSERT_FALSE(watch.due(1, false, 300));    // host reports the link
    TEST_ASSERT_FALSE(watch.due(1, false, 60000));
    TEST_ASSERT_FALSE(watch.due(0, false, 60100));  // link gone, advertising not yet back
    TEST_ASSERT_FALSE(watch.due(0, true, 60200));   // the disconnect handler started it
    TEST_ASSERT_FALSE(watch.due(0, false, 90000));
    TEST_ASSERT_TRUE(watch.due(0, false, 91500));
}

void test_the_millisecond_clock_may_wrap() {
    advertising_watch::Watch watch(1500, 3000);
    TEST_ASSERT_FALSE(watch.due(0, false, 0xFFFFFF00u));
    TEST_ASSERT_FALSE(watch.due(0, false, 0xFFFFFFF0u));
    TEST_ASSERT_TRUE(watch.due(0, false, 0x000004DCu));  // 1,500 ms later
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_foreground_job_needs_only_the_block);
    RUN_TEST(test_background_job_is_skipped_below_its_budget);
    RUN_TEST(test_background_job_runs_with_its_budget);
    RUN_TEST(test_block_is_checked_before_the_total);
    RUN_TEST(test_worker_needs_its_stack_in_one_block_and_the_budget_after_it);
    RUN_TEST(test_advertising_is_left_alone_while_it_runs_or_a_central_is_connected);
    RUN_TEST(test_advertising_starts_again_after_the_grace_time);
    RUN_TEST(test_a_start_that_did_not_help_is_repeated);
    RUN_TEST(test_a_connection_being_set_up_resets_the_grace_time);
    RUN_TEST(test_the_millisecond_clock_may_wrap);
    return UNITY_END();
}
