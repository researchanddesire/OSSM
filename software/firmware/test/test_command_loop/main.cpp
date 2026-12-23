// The Bluetooth loop with its real queue, in simulated time. A client writes
// commands at chosen moments, and each write's wake-up can be dropped.
#include <unity.h>

#include <map>
#include <string>
#include <vector>

#include "command_loop.h"
#include "utils/bounded_queue.h"

namespace {
using command_loop::kCompareEveryMs;
using command_loop::kLongestSleepMs;

const std::string stop = "go:menu";

struct Bench {
    struct Write {
        std::string command;
        bool wakes;
    };
    struct Ran {
        std::string command;
        uint32_t atMs;
    };

    BoundedQueue<std::string, 64> queue;
    std::multimap<uint32_t, Write> writes;
    std::vector<Ran> ran;
    std::vector<uint32_t> compared, slept;
    uint32_t now = 0;
    uint32_t comparedAtMs = 0;
    bool known = false;
    bool woken = false;  // stays until the next sleep takes it, as in FreeRTOS

    explicit Bench(uint32_t startMs = 1000) : now(startMs), comparedAtMs(startMs) {}

    void write(uint32_t atMs, const std::string &command, bool wakes = true) {
        writes.insert({atMs, {command, wakes}});
    }
    void runUntil(uint32_t endMs) {
        while (static_cast<int32_t>(now - endMs) < 0) command_loop::pass(*this, comparedAtMs);
    }
    uint32_t ranAt(const std::string &command) const {
        for (const Ran &one : ran)
            if (one.command == command) return one.atMs;
        TEST_FAIL_MESSAGE(("never ran: " + command).c_str());
        return 0;
    }

    // The port of command_loop::pass().
    bool runNext() {
        std::string command;
        if (!queue.pop(command)) return false;
        ran.push_back({command, now});
        return true;
    }
    void pause() { oneMillisecond(); }
    uint32_t nowMs() const { return now; }
    bool stateKnown() const { return known; }
    void compareState(uint32_t atMs) {
        compared.push_back(atMs);
        known = true;
    }
    void sleep(uint32_t ms) {
        TEST_ASSERT_TRUE_MESSAGE(ms > 0, "the loop kept the core to itself");
        slept.push_back(ms);
        for (; ms > 0 && !woken; --ms) oneMillisecond();
        woken = false;
    }

private:
    void oneMillisecond() {
        ++now;
        const auto due = writes.equal_range(now);
        for (auto one = due.first; one != due.second; ++one) {
            command_loop::put(queue, one->second.command, one->second.command == stop);
            if (one->second.wakes) woken = true;
        }
    }
};
}  // namespace

void setUp() {}
void tearDown() {}

void test_a_command_runs_in_the_moment_it_is_written() {
    // At every place in the loop's 20 ms between two looks at the state.
    for (uint32_t at = 1100; at < 1100 + 2 * kCompareEveryMs; ++at) {
        Bench bench;
        bench.write(at, stop);
        bench.runUntil(1300);
        TEST_ASSERT_EQUAL_UINT32(at, bench.ranAt(stop));
    }
}

void test_a_stop_whose_wakeup_is_lost_waits_10_ms_at_most() {
    uint32_t longest = 0;
    for (uint32_t at = 1100; at < 1100 + 2 * kCompareEveryMs; ++at) {
        Bench bench;
        bench.write(at, stop, false);
        bench.runUntil(1300);
        longest = std::max(longest, bench.ranAt(stop) - at);
    }
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(10, longest);
    // The test would pass without dropping anything if this were 0.
    TEST_ASSERT_GREATER_THAN_UINT32(0, longest);
}

void test_the_order_is_kept_with_and_without_wakeups() {
    for (const bool wakes : {true, false}) {
        Bench bench;
        const std::vector<std::string> written = {"set:speed:40", "go:strokeEngine", "set:depth:60", stop,
                                                  "go:simplePenetration", stop};
        uint32_t at = 1100;
        for (const std::string &command : written) bench.write(at += 3, command, wakes);
        bench.runUntil(1300);
        TEST_ASSERT_EQUAL_size_t(written.size(), bench.ran.size());
        for (size_t n = 0; n < written.size(); ++n)
            TEST_ASSERT_EQUAL_STRING(written[n].c_str(), bench.ran[n].command.c_str());
    }
}

void test_a_run_command_and_its_stop_in_one_moment() {
    for (const bool wakes : {true, false}) {
        Bench bench;
        bench.write(1100, "go:strokeEngine", wakes);
        bench.write(1100, stop, wakes);
        bench.runUntil(1300);
        TEST_ASSERT_EQUAL_size_t(2, bench.ran.size());
        TEST_ASSERT_EQUAL_STRING(stop.c_str(), bench.ran[1].command.c_str());
        TEST_ASSERT_EQUAL_UINT32(1, bench.ran[1].atMs - bench.ran[0].atMs);
    }
}

void test_a_stop_does_not_wait_behind_a_full_queue() {
    for (const bool wakes : {true, false}) {
        Bench bench;
        for (int n = 0; n < 70; ++n) bench.write(1100, "set:speed:" + std::to_string(n), wakes);
        bench.write(1100, stop, wakes);
        bench.runUntil(1300);
        // Of the others none is left, and none runs after it.
        TEST_ASSERT_EQUAL_size_t(1, bench.ran.size());
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(1100 + kLongestSleepMs, bench.ranAt(stop));
    }
}

void test_a_full_queue_refuses_everything_but_a_stop() {
    BoundedQueue<std::string, 2> queue;
    TEST_ASSERT_TRUE(command_loop::put(queue, std::string("set:speed:1"), false));
    TEST_ASSERT_TRUE(command_loop::put(queue, std::string("set:speed:2"), false));
    TEST_ASSERT_FALSE(command_loop::put(queue, std::string("set:speed:3"), false));
    TEST_ASSERT_EQUAL_size_t(2, queue.size());
    TEST_ASSERT_TRUE(command_loop::put(queue, stop, true));
    TEST_ASSERT_EQUAL_size_t(1, queue.size());
}

void test_the_state_is_compared_every_20_ms_and_after_a_command() {
    Bench bench;
    bench.write(1507, "set:speed:10");
    bench.runUntil(2000);
    TEST_ASSERT_EQUAL_UINT32(1000, bench.compared.front());
    bool afterCommand = false;
    for (size_t n = 1; n < bench.compared.size(); ++n) {
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(kCompareEveryMs, bench.compared[n] - bench.compared[n - 1]);
        afterCommand |= bench.compared[n] == 1508;  // a turn for the other tasks lies between
    }
    TEST_ASSERT_TRUE(afterCommand);
}

void test_a_new_client_hears_the_state_at_once() {
    Bench bench;
    bench.runUntil(1105);
    const size_t before = bench.compared.size();
    bench.known = false;
    command_loop::pass(bench, bench.comparedAtMs);
    TEST_ASSERT_EQUAL_size_t(before + 1, bench.compared.size());
}

void test_at_rest_it_looks_100_times_a_second_and_not_1000_times() {
    Bench bench;
    bench.runUntil(11000);
    TEST_ASSERT_EQUAL_size_t(1000, bench.slept.size());
    TEST_ASSERT_EQUAL_size_t(500, bench.compared.size());
    for (const uint32_t ms : bench.slept) TEST_ASSERT_LESS_OR_EQUAL_UINT32(kLongestSleepMs, ms);
}

void test_a_flood_leaves_time_for_the_other_tasks() {
    // Five commands in every millisecond: one runs in each, and most of the
    // others find no room. The Stop at the end takes the last free place and
    // waits for the 63 before it, as it always did.
    Bench bench;
    for (uint32_t at = 1100; at < 1400; ++at)
        for (int n = 0; n < 5; ++n) bench.write(at, "stream:" + std::to_string(n) + ":50");
    bench.write(1400, stop);
    bench.runUntil(1600);
    for (size_t n = 1; n < bench.ran.size(); ++n)
        TEST_ASSERT_EQUAL_UINT32(1, bench.ran[n].atMs - bench.ran[n - 1].atMs);
    TEST_ASSERT_EQUAL_STRING(stop.c_str(), bench.ran.back().command.c_str());
    TEST_ASSERT_EQUAL_UINT32(1463, bench.ran.back().atMs);
}

void test_the_clock_may_start_over() {
    Bench bench(UINT32_MAX - 200);
    bench.runUntil(300);
    TEST_ASSERT_EQUAL_size_t(26, bench.compared.size());
    for (size_t n = 1; n < bench.compared.size(); ++n)
        TEST_ASSERT_EQUAL_UINT32(kCompareEveryMs, bench.compared[n] - bench.compared[n - 1]);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_command_runs_in_the_moment_it_is_written);
    RUN_TEST(test_a_stop_whose_wakeup_is_lost_waits_10_ms_at_most);
    RUN_TEST(test_the_order_is_kept_with_and_without_wakeups);
    RUN_TEST(test_a_run_command_and_its_stop_in_one_moment);
    RUN_TEST(test_a_stop_does_not_wait_behind_a_full_queue);
    RUN_TEST(test_a_full_queue_refuses_everything_but_a_stop);
    RUN_TEST(test_the_state_is_compared_every_20_ms_and_after_a_command);
    RUN_TEST(test_a_new_client_hears_the_state_at_once);
    RUN_TEST(test_at_rest_it_looks_100_times_a_second_and_not_1000_times);
    RUN_TEST(test_a_flood_leaves_time_for_the_other_tasks);
    RUN_TEST(test_the_clock_may_start_over);
    return UNITY_END();
}
