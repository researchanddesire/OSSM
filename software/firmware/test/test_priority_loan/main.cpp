#include <unity.h>

#include <initializer_list>

#include "priority_loan.h"

using priority_loan::looksUntilOverdue;
using priority_loan::Watch;

namespace {
constexpr unsigned own = 5;
constexpr unsigned wifi = 23;

// How FreeRTOS treats the priority of a task that holds locks (ESP-IDF 4.4,
// freertos/tasks.c). The function that each rule comes from is named beside it.
struct Task {
    unsigned base = own;
    unsigned running = own;
    unsigned locks = 0;
    unsigned changes = 0;

    void take() { ++locks; }
    // xTaskPriorityDisinherit
    void give() {
        if (--locks == 0) running = base;
    }
    // xTaskPriorityInherit: a higher task waits for a lock that this one holds.
    void lend(unsigned priority) {
        if (running < priority) running = priority;
    }
    // uxTaskPriorityGet
    unsigned priority() const { return running; }
    // vTaskPrioritySet
    void setPriority(unsigned priority) {
        ++changes;
        betweenChanges();
        if (base == priority) return;
        if (base == running) running = priority;
        base = priority;
    }
    // What another task does before change number `changes` arrives.
    unsigned endLoanBefore = 0, lendBefore = 0;
    void betweenChanges() {
        if (changes == endLoanBefore) give();
        if (changes == lendBefore) lend(24);
    }
};

// The MQTT client while it connects: it holds its own lock throughout, and
// once in a while a short lock of the network stack.
Task connecting() {
    Task task;
    task.take();
    return task;
}

void waitForShortLock(Task &task, unsigned priority) {
    task.take();
    task.lend(priority);
    task.give();
}
}  // namespace

void setUp() {}
void tearDown() {}

// The reason for all of this: one short wait raises the task until it gives
// its last lock back.
void test_freertos_keeps_the_loan_while_the_task_holds_any_lock() {
    Task task = connecting();
    waitForShortLock(task, wifi);
    TEST_ASSERT_EQUAL(wifi, task.priority());
    task.setPriority(own);  // no effect on a lent priority
    TEST_ASSERT_EQUAL(wifi, task.priority());
    task.give();
    TEST_ASSERT_EQUAL(own, task.priority());
}

void test_an_overdue_loan_is_taken_back() {
    Task task = connecting();
    Watch watch;
    waitForShortLock(task, wifi);
    for (unsigned look = 1; look < looksUntilOverdue; ++look) {
        TEST_ASSERT_EQUAL(0, watch.look(task, own));
        TEST_ASSERT_EQUAL(wifi, task.priority());
    }
    TEST_ASSERT_EQUAL(wifi, watch.look(task, own));
    TEST_ASSERT_EQUAL(own, task.priority());
    TEST_ASSERT_EQUAL(own, task.base);
    task.give();
    TEST_ASSERT_EQUAL(own, task.priority());
}

void test_a_loan_that_still_serves_its_purpose_is_left_alone() {
    Task task;  // holds nothing else: FreeRTOS ends the loan by itself
    Watch watch;
    for (int turn = 0; turn < 100; ++turn) {
        task.take();
        task.lend(wifi);
        TEST_ASSERT_EQUAL(0, watch.look(task, own));
        task.give();
        TEST_ASSERT_EQUAL(0, watch.look(task, own));
    }
    TEST_ASSERT_EQUAL(0, task.changes);
}

void test_every_loan_of_one_connection_is_taken_back() {
    Task task = connecting();
    Watch watch;
    for (unsigned lent : {18u, 24u, 23u, 6u}) {
        waitForShortLock(task, lent);
        TEST_ASSERT_EQUAL(0, watch.look(task, own));
        TEST_ASSERT_EQUAL(lent, watch.look(task, own));
        TEST_ASSERT_EQUAL(own, task.priority());
    }
}

void test_a_task_at_its_own_priority_or_below_is_never_changed() {
    Task task = connecting();
    Watch watch;
    for (int look = 0; look < 1000; ++look) TEST_ASSERT_EQUAL(0, watch.look(task, own));
    task.setPriority(1);
    TEST_ASSERT_EQUAL(0, watch.look(task, own));
    TEST_ASSERT_EQUAL(0, watch.look(task, own));
    TEST_ASSERT_EQUAL(1, task.priority());
    TEST_ASSERT_EQUAL(1, task.changes);
}

// The task runs on the other core meanwhile, so its last lock can be given
// back between the look and either change.
void test_a_loan_that_ends_at_the_same_moment_leaves_the_own_priority() {
    for (unsigned change : {1u, 2u}) {
        Task task = connecting();
        Watch watch;
        waitForShortLock(task, wifi);
        task.endLoanBefore = change;
        watch.look(task, own);
        TEST_ASSERT_EQUAL(wifi, watch.look(task, own));
        TEST_ASSERT_EQUAL(own, task.priority());
        TEST_ASSERT_EQUAL(own, task.base);
    }
}

void test_a_new_loan_at_the_same_moment_is_taken_back_by_the_next_looks() {
    for (unsigned change : {1u, 2u}) {
        Task task = connecting();
        Watch watch;
        waitForShortLock(task, wifi);
        task.lendBefore = change;
        watch.look(task, own);
        TEST_ASSERT_EQUAL(wifi, watch.look(task, own));
        TEST_ASSERT_EQUAL(24, task.priority());
        watch.look(task, own);
        TEST_ASSERT_EQUAL(24, watch.look(task, own));
        TEST_ASSERT_EQUAL(own, task.priority());
        task.give();
        TEST_ASSERT_EQUAL(own, task.priority());
        TEST_ASSERT_EQUAL(own, task.base);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_freertos_keeps_the_loan_while_the_task_holds_any_lock);
    RUN_TEST(test_an_overdue_loan_is_taken_back);
    RUN_TEST(test_a_loan_that_still_serves_its_purpose_is_left_alone);
    RUN_TEST(test_every_loan_of_one_connection_is_taken_back);
    RUN_TEST(test_a_task_at_its_own_priority_or_below_is_never_changed);
    RUN_TEST(test_a_loan_that_ends_at_the_same_moment_leaves_the_own_priority);
    RUN_TEST(test_a_new_loan_at_the_same_moment_is_taken_back_by_the_next_looks);
    return UNITY_END();
}
