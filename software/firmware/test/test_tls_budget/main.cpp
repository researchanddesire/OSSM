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

// The worker asks for 1 KB less than it was let in for.
void test_a_round_that_was_let_in_is_not_skipped_for_a_small_dip() {
    const size_t inWorker = kBackground - 1024;
    // Let in with 55,704 B; 46,136 B once the worker existed; 43,980 B when
    // it looked (Test Rig, 2026-12-09). Skipped then for 52 bytes.
    TEST_ASSERT_TRUE(tls_budget::workerFits(55704, 24576, kStack, kBackground));
    TEST_ASSERT_TRUE(Verdict::Ok == tls_budget::check(43980, 24576, false, kBlock, inWorker));
    TEST_ASSERT_TRUE(Verdict::HeapTooLow ==
                     tls_budget::check(inWorker - 1, 24576, false, kBlock, inWorker));
}

// From the check (client created) the start took 27.7 to 31.6 KB; a
// reconnect finds the client's 6 KB task already there.
static const size_t kBrokerStart = 36 * 1024;
static const size_t kBrokerReconnect = 29 * 1024;
static const size_t kMqttTask = 6144;

void test_the_broker_connects_only_when_its_handshake_fits() {
    // At the check, no remote. Test Rig: 43.2 KB with the HAT setting on.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(43180, 24576, kBrokerStart, kBlock));
    // Test Rig Thailand, staging build with an OSSM HAT: a 38 KB budget
    // missed these by 24 to 136 bytes and MQTT never started.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(38888, 24576, kBrokerStart, kBlock));
    TEST_ASSERT_TRUE(tls_budget::brokerFits(38776, 24576, kBrokerStart, kBlock));
    // The same machine with a RADR linked. Starting from there left 1.6 to
    // 3.5 KB, and 384 bytes once the RADR was driving a pattern.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(32212, 24576, kBrokerStart, kBlock));
    TEST_ASSERT_FALSE(tls_budget::brokerFits(30964, 22528, kBrokerStart, kBlock));
    // A reconnect needs less: the client's task is already there.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(38776 - kMqttTask, 24576, kBrokerReconnect, kBlock));
    TEST_ASSERT_FALSE(tls_budget::brokerFits(32212 - kMqttTask, 22528, kBrokerReconnect, kBlock));
    // Waiting to reconnect on that machine, no remote: 30,824 and 30,980 B.
    TEST_ASSERT_TRUE(tls_budget::brokerFits(30824, 12800, kBrokerReconnect, kBlock));
    // With the RADR driving Stroke Engine: 20,912 B.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(20912, 12800, kBrokerReconnect, kBlock));
    // Enough in total, but in pieces.
    TEST_ASSERT_FALSE(tls_budget::brokerFits(60000, kBlock - 1, kBrokerStart, kBlock));
}

void test_a_tls_task_takes_over_the_pause_its_creator_took() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_FALSE(pauses.any());
    TEST_ASSERT_TRUE(pauses.offer());   // the action, before the task exists
    TEST_ASSERT_TRUE(pauses.any());
    TEST_ASSERT_TRUE(pauses.adopt());   // the task's session
    TEST_ASSERT_FALSE(pauses.adopt());  // nothing left to take over
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
}

void test_a_session_without_an_offer_takes_its_own_pause() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_FALSE(pauses.adopt());
    TEST_ASSERT_TRUE(pauses.own());
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
}

// The pairing page's task was still winding down when an update check
// started: with one shared flag the first to end released MQTT under the
// other's handshake.
void test_one_job_ending_does_not_release_the_other() {
    tls_budget::PauseHandoff pauses;
    TEST_ASSERT_TRUE(pauses.offer());   // pairing page
    TEST_ASSERT_TRUE(pauses.adopt());
    TEST_ASSERT_FALSE(pauses.offer());  // update check: not the first pause
    TEST_ASSERT_TRUE(pauses.adopt());
    pauses.release();                   // the pairing task ends
    TEST_ASSERT_TRUE(pauses.any());
    pauses.release();                   // the update check ends
    TEST_ASSERT_FALSE(pauses.any());
}

void test_a_task_that_was_never_created_gives_its_pause_back() {
    tls_budget::PauseHandoff pauses;
    pauses.offer();
    TEST_ASSERT_TRUE(pauses.adopt());  // resumeMqttAfterTls
    pauses.release();
    TEST_ASSERT_FALSE(pauses.any());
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
    RUN_TEST(test_a_round_that_was_let_in_is_not_skipped_for_a_small_dip);
    RUN_TEST(test_the_broker_connects_only_when_its_handshake_fits);
    RUN_TEST(test_a_tls_task_takes_over_the_pause_its_creator_took);
    RUN_TEST(test_a_session_without_an_offer_takes_its_own_pause);
    RUN_TEST(test_one_job_ending_does_not_release_the_other);
    RUN_TEST(test_a_task_that_was_never_created_gives_its_pause_back);
    RUN_TEST(test_advertising_is_left_alone_while_it_runs_or_a_central_is_connected);
    RUN_TEST(test_advertising_starts_again_after_the_grace_time);
    RUN_TEST(test_a_start_that_did_not_help_is_repeated);
    RUN_TEST(test_a_connection_being_set_up_resets_the_grace_time);
    RUN_TEST(test_the_millisecond_clock_may_wrap);
    return UNITY_END();
}
