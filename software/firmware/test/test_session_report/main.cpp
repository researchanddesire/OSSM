#include <math.h>
#include <unity.h>

#include <vector>

#include "../../src/ossm/session_report.h"

// What an OSSM counts of its own session and when it reports it
// (researchanddesire/rad-app#3688).

using session_report::Counter;
using session_report::Journal;
using session_report::Point;

void setUp() {}
void tearDown() {}

// A carriage on a sine of `strokeMm`, looked at every 10 ms.
static void play(Counter &counter, uint32_t &now, float strokeMm, float perSecond, uint32_t ms,
                 float wobbleMm = 0) {
    const uint32_t began = now;
    for (; now - began < ms; now += 10) {
        const float phase = (now - began) / 1000.0f * perSecond * 2.0f * static_cast<float>(M_PI);
        const float wobble = (now / 10) % 2 == 0 ? wobbleMm : -wobbleMm;
        counter.look(now, 50 + strokeMm / 2 * (1 - cosf(phase)) + wobble);
    }
}

static void test_strokes_path_and_time() {
    Counter counter;
    counter.begin(50);
    uint32_t now = 1000;
    play(counter, now, 80, 1.5f, 60000);
    // 90 times out and in.
    TEST_ASSERT_UINT32_WITHIN(1, 179, counter.counts().strokes);
    TEST_ASSERT_FLOAT_WITHIN(0.01f * 14400, 14400, counter.counts().pathHundredths / 100.0f);
    TEST_ASSERT_UINT32_WITHIN(200, 60000, counter.counts().playingMs);
}

static void test_nothing_counts_before_the_first_move() {
    Counter counter;
    counter.begin(100);
    for (uint32_t now = 0; now < 60000; now += 10) counter.look(now, 100);
    TEST_ASSERT_FALSE(counter.moved());
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().playingMs);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().strokes);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().pathHundredths);
}

static void test_trembling_at_rest_counts_nothing() {
    Counter counter;
    counter.begin(100);
    for (uint32_t now = 0; now < 600000; now += 10)
        counter.look(now, 100 + ((now / 10) % 2 == 0 ? 0.2f : -0.2f));
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().playingMs);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().strokes);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().pathHundredths);
}

static void test_trembling_during_strokes_adds_no_stroke() {
    Counter counter;
    counter.begin(50);
    uint32_t now = 1000;
    play(counter, now, 20, 0.5f, 60000, 0.1f);
    TEST_ASSERT_UINT32_WITHIN(1, 59, counter.counts().strokes);
    TEST_ASSERT_FLOAT_WITHIN(0.02f * 1200, 1200, counter.counts().pathHundredths / 100.0f);
}

static void test_a_pause_of_ten_seconds_counts_a_longer_one_does_not() {
    Counter counter;
    counter.begin(0);
    counter.look(0, 10);
    counter.look(10000, 20);
    TEST_ASSERT_EQUAL_UINT32(10000, counter.counts().playingMs);
    counter.look(20001, 30);
    TEST_ASSERT_EQUAL_UINT32(10000, counter.counts().playingMs);
    counter.look(20101, 40);
    TEST_ASSERT_EQUAL_UINT32(10100, counter.counts().playingMs);
    // The path and the strokes know no pause.
    TEST_ASSERT_EQUAL_UINT32(4000, counter.counts().pathHundredths);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().strokes);
}

static void test_a_slow_creep_is_motion() {
    Counter counter;
    counter.begin(0);
    // A tenth of a millimetre a second, for a minute.
    for (uint32_t now = 0; now <= 60000; now += 10) counter.look(now, now / 10000.0f);
    TEST_ASSERT_UINT32_WITHIN(6000, 55000, counter.counts().playingMs);
    TEST_ASSERT_UINT32_WITHIN(60, 600, counter.counts().pathHundredths);
}

static void test_a_new_session_counts_from_zero() {
    Counter counter;
    counter.begin(50);
    uint32_t now = 1000;
    play(counter, now, 80, 1, 5000);
    TEST_ASSERT_TRUE(counter.counts().strokes > 0);
    counter.begin(10);
    TEST_ASSERT_FALSE(counter.moved());
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().playingMs);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().strokes);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().pathHundredths);
    // The first move is no change of direction.
    counter.look(now, 20);
    TEST_ASSERT_EQUAL_UINT32(0, counter.counts().strokes);
    TEST_ASSERT_EQUAL_UINT32(1000, counter.counts().pathHundredths);
}

static void test_an_unreadable_position_is_left_out() {
    Counter counter;
    counter.begin(0);
    counter.look(0, 10);
    counter.look(10, NAN);
    counter.look(20, 20);
    TEST_ASSERT_EQUAL_UINT32(2000, counter.counts().pathHundredths);
    TEST_ASSERT_EQUAL_UINT32(20, counter.counts().playingMs);
}

static void test_the_clock_may_roll_over() {
    Counter counter;
    counter.begin(0);
    counter.look(0xFFFFFFF0u, 10);
    counter.look(0x00000010u, 20);
    TEST_ASSERT_EQUAL_UINT32(32, counter.counts().playingMs);
}

static void test_a_long_session_keeps_short_moves() {
    Counter counter;
    counter.begin(0);
    // 40 km in moves of 100 mm, then ten of 1 mm.
    for (uint32_t n = 1; n <= 400000; n++) counter.look(n * 100, n % 2 ? 100 : 0);
    const uint64_t before = counter.counts().pathHundredths;
    TEST_ASSERT_TRUE(before == 400000ull * 10000);
    for (uint32_t n = 1; n <= 10; n++) counter.look(40000000 + n * 100, n);
    TEST_ASSERT_TRUE(counter.counts().pathHundredths - before == 1000);
}

// Runs the journal as the reporting task does, once a second, and tells when
// it reported and with how many points.
struct Sent {
    uint32_t at;
    int points;
};
static std::vector<Sent> reports(Journal &journal, uint32_t from, uint32_t to,
                                 bool (*moving)(uint32_t), bool (*online)(uint32_t)) {
    std::vector<Sent> sent;
    for (uint32_t now = from; now <= to; now += 1000) {
        const Journal::Due due = journal.look(now, moving(now));
        Point point;
        point.atMs = now;
        if (due == Journal::Due::Report && online(now)) {
            sent.push_back({now, journal.waiting() + 1});
            journal.sent(now);
        } else if (due != Journal::Due::Nothing && moving(now)) {
            journal.keep(point);
        }
    }
    return sent;
}
static bool always(uint32_t) { return true; }
static bool never(uint32_t) { return false; }

static void test_a_report_every_two_seconds_with_a_point_a_second() {
    Journal journal;
    journal.begin(session_report::intervalMs(2));
    const auto sent = reports(journal, 5000, 65000, always, always);
    TEST_ASSERT_EQUAL(31, sent.size());
    TEST_ASSERT_EQUAL_UINT32(5000, sent[0].at);  // at once, so the session exists
    TEST_ASSERT_EQUAL(1, sent[0].points);
    for (size_t n = 1; n < sent.size(); n++) {
        TEST_ASSERT_EQUAL_UINT32(2000, sent[n].at - sent[n - 1].at);
        TEST_ASSERT_EQUAL(2, sent[n].points);
    }
}

static void test_fewer_reports_keep_every_point() {
    for (uint32_t seconds = 1; seconds <= 10; seconds++) {
        Journal journal;
        journal.begin(session_report::intervalMs(seconds));
        const auto sent = reports(journal, 0, 60000, always, always);
        TEST_ASSERT_EQUAL(60 / seconds + 1, sent.size());
        for (size_t n = 1; n < sent.size(); n++) TEST_ASSERT_EQUAL(seconds, sent[n].points);
    }
}

static void test_an_interval_nobody_should_ask_for_is_two_seconds() {
    TEST_ASSERT_EQUAL_UINT32(2000, session_report::intervalMs(0));
    TEST_ASSERT_EQUAL_UINT32(2000, session_report::intervalMs(11));
    TEST_ASSERT_EQUAL_UINT32(10000, session_report::intervalMs(10));
    TEST_ASSERT_EQUAL_UINT32(1000, session_report::intervalMs(1));
}

static void test_at_rest_it_reports_every_twelve_seconds() {
    Journal journal;
    journal.begin(session_report::intervalMs(2));
    const auto sent = reports(journal, 0, 60000, never, always);
    TEST_ASSERT_EQUAL(6, sent.size());
    for (const Sent &report : sent) TEST_ASSERT_EQUAL(1, report.points);
    TEST_ASSERT_EQUAL_UINT32(12000, sent[1].at);
}

static void test_a_point_before_a_pause_is_not_held_back() {
    Journal journal;
    journal.begin(session_report::intervalMs(5));
    // Two seconds of play, then rest.
    const auto sent = reports(journal, 0, 6000, [](uint32_t now) { return now <= 2000; }, always);
    TEST_ASSERT_EQUAL(2, sent.size());
    TEST_ASSERT_EQUAL_UINT32(5000, sent[1].at);
    TEST_ASSERT_EQUAL(3, sent[1].points);
}

static void test_offline_the_newest_points_stay() {
    Journal journal;
    journal.begin(session_report::intervalMs(2));
    const auto sent = reports(journal, 0, 40000, always,
                              [](uint32_t now) { return now < 10000 || now >= 30000; });
    size_t after = 0;
    while (sent[after].at < 10000) after++;
    TEST_ASSERT_EQUAL_UINT32(30000, sent[after].at);
    TEST_ASSERT_EQUAL(session_report::kMostPoints, sent[after].points);
    TEST_ASSERT_EQUAL(2, sent[after + 1].points);
}

static void test_waiting_points_come_oldest_first() {
    Journal journal;
    journal.begin(1000);
    journal.sent(0);
    for (uint32_t n = 1; n <= 25; n++) {
        Point point;
        point.atMs = n * 1000;
        journal.keep(point);
    }
    TEST_ASSERT_EQUAL(session_report::kMostPoints - 1, journal.waiting());
    for (uint8_t n = 0; n < journal.waiting(); n++)
        TEST_ASSERT_EQUAL_UINT32((17 + n) * 1000, journal.point(n).atMs);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_strokes_path_and_time);
    RUN_TEST(test_nothing_counts_before_the_first_move);
    RUN_TEST(test_trembling_at_rest_counts_nothing);
    RUN_TEST(test_trembling_during_strokes_adds_no_stroke);
    RUN_TEST(test_a_pause_of_ten_seconds_counts_a_longer_one_does_not);
    RUN_TEST(test_a_slow_creep_is_motion);
    RUN_TEST(test_a_new_session_counts_from_zero);
    RUN_TEST(test_an_unreadable_position_is_left_out);
    RUN_TEST(test_the_clock_may_roll_over);
    RUN_TEST(test_a_long_session_keeps_short_moves);
    RUN_TEST(test_a_report_every_two_seconds_with_a_point_a_second);
    RUN_TEST(test_fewer_reports_keep_every_point);
    RUN_TEST(test_an_interval_nobody_should_ask_for_is_two_seconds);
    RUN_TEST(test_at_rest_it_reports_every_twelve_seconds);
    RUN_TEST(test_a_point_before_a_pause_is_not_held_back);
    RUN_TEST(test_offline_the_newest_points_stay);
    RUN_TEST(test_waiting_points_come_oldest_first);
    return UNITY_END();
}
