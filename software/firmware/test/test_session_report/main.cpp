#include <ArduinoFake.h>
#include <ArduinoJson.h>
#include <math.h>
#include <unity.h>

#include <vector>

#include "ossm/session_report.h"
#include "ossm/state_json.hpp"

// What an OSSM counts of its own session and when it reports it
// (researchanddesire/rad-app#3688).

using session_report::Counter;
using session_report::Point;
using session_report::Session;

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

// A play as the OSSM runs it: a look every 10 ms, and the reporting task, which
// looks every 100 ms whether a report is due. `online` says whether one goes
// out at that moment.
struct Sent {
    uint32_t at;
    session_report::Report report;
};
static constexpr const char *kId = "0f1e2d3c-0000-4000-8000-000000000001";

static Point pointAt(uint32_t now, float mm) {
    Point point;
    point.atMs = now;
    point.positionMm = mm;
    point.speed = 40;
    return point;
}

static float sine(uint32_t now) { return 40 * (1 - cosf(now / 1000.0f * 2 * static_cast<float>(M_PI))); }

static std::vector<Sent> run(Session &session, uint32_t from, uint32_t to, float (*at)(uint32_t),
                             bool (*online)(uint32_t)) {
    std::vector<Sent> sent;
    for (uint32_t now = from; now != to; now += 10) {
        session.look(pointAt(now, at(now)));
        if (now % 100 != 0 || !session.due(now) || !online(now)) continue;
        Sent one;
        one.at = now;
        session.take(now, one.report);
        session.sent(one.report, now);
        sent.push_back(one);
    }
    return sent;
}
static bool always(uint32_t) { return true; }
static bool never(uint32_t) { return false; }

static void test_a_report_every_two_seconds_with_a_point_a_second() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(5000, sine(5000)));
    const auto sent = run(session, 5000, 65010, sine, always);
    TEST_ASSERT_EQUAL(31, sent.size());
    TEST_ASSERT_EQUAL_UINT32(5000, sent[0].at);  // at once, so the session exists
    TEST_ASSERT_EQUAL(1, sent[0].report.points);
    TEST_ASSERT_EQUAL_STRING(kId, sent[0].report.id);
    for (size_t n = 1; n < sent.size(); n++) {
        TEST_ASSERT_EQUAL_UINT32(2000, sent[n].at - sent[n - 1].at);
        TEST_ASSERT_EQUAL(2, sent[n].report.points);
        TEST_ASSERT_EQUAL_UINT32(5000, sent[n].report.beganMs);
        TEST_ASSERT_EQUAL_UINT32(sent[n].at, sent[n].report.sentMs);
        TEST_ASSERT_FALSE(sent[n].report.last);
    }
    // 60 s with a stroke out and one in every second, 80 mm each.
    TEST_ASSERT_UINT32_WITHIN(2, 119, sent.back().report.counts.strokes);
    TEST_ASSERT_FLOAT_WITHIN(20, 9600, sent.back().report.counts.pathHundredths / 100.0f);
}

static void test_fewer_reports_keep_every_point() {
    for (uint32_t seconds = 1; seconds <= 10; seconds++) {
        Session session;
        session.begin(kId, session_report::intervalMs(seconds), pointAt(0, 0));
        const auto sent = run(session, 0, 60010, sine, always);
        TEST_ASSERT_EQUAL(60 / seconds + 1, sent.size());
        uint32_t next = 0;
        for (const Sent &one : sent)
            for (uint8_t n = 0; n < one.report.points; n++, next += 1000)
                TEST_ASSERT_EQUAL_UINT32(next, one.report.point[n].atMs);
        TEST_ASSERT_EQUAL_UINT32(sent.back().at + 1000, next);
    }
}

static void test_an_interval_nobody_should_ask_for_is_two_seconds() {
    TEST_ASSERT_EQUAL_UINT32(2000, session_report::intervalMs(0));
    TEST_ASSERT_EQUAL_UINT32(2000, session_report::intervalMs(11));
    TEST_ASSERT_EQUAL_UINT32(10000, session_report::intervalMs(10));
    TEST_ASSERT_EQUAL_UINT32(1000, session_report::intervalMs(1));
}

static void test_at_rest_it_reports_every_twelve_seconds() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 30));
    const auto sent = run(session, 0, 60010, [](uint32_t) { return 30.0f; }, always);
    TEST_ASSERT_EQUAL(6, sent.size());
    for (const Sent &one : sent) TEST_ASSERT_EQUAL(1, one.report.points);
    TEST_ASSERT_EQUAL_UINT32(12000, sent[1].at);
}

static void test_a_point_before_a_pause_is_not_held_back() {
    Session session;
    session.begin(kId, session_report::intervalMs(5), pointAt(0, 0));
    // Two and a half seconds of play, then rest.
    const auto sent = run(session, 0, 8000, [](uint32_t now) { return sine(now < 2500 ? now : 2500); }, always);
    TEST_ASSERT_EQUAL(2, sent.size());
    TEST_ASSERT_EQUAL_UINT32(5000, sent[1].at);
    TEST_ASSERT_EQUAL(3, sent[1].report.points);
    TEST_ASSERT_EQUAL_UINT32(3000, sent[1].report.point[2].atMs);
}

// 20 s without a connection cost ten points of the curve, and no count.
static void test_a_lost_connection_costs_only_points() {
    Session away, steady;
    away.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    steady.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    const auto sent = run(away, 0, 40010, sine, [](uint32_t now) { return now < 10000 || now >= 30000; });
    const auto all = run(steady, 0, 40010, sine, always);
    size_t after = 0;
    while (sent[after].at < 10000) after++;
    TEST_ASSERT_EQUAL_UINT32(30000, sent[after].at);
    TEST_ASSERT_EQUAL(session_report::kMostPoints, sent[after].report.points);
    for (uint8_t n = 0; n < session_report::kMostPoints; n++)
        TEST_ASSERT_EQUAL_UINT32(21000 + n * 1000, sent[after].report.point[n].atMs);
    TEST_ASSERT_EQUAL(2, sent[after + 1].report.points);
    TEST_ASSERT_EQUAL_UINT32(all.back().report.counts.playingMs, sent.back().report.counts.playingMs);
    TEST_ASSERT_EQUAL_UINT32(all.back().report.counts.strokes, sent.back().report.counts.strokes);
    TEST_ASSERT_TRUE(all.back().report.counts.pathHundredths == sent.back().report.counts.pathHundredths);
}

static void test_a_slow_message_loses_no_point() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    session_report::Report first, second;
    session.take(0, first);
    // It takes three and a half seconds to go out.
    for (uint32_t now = 10; now <= 3500; now += 10) session.look(pointAt(now, sine(now)));
    session.sent(first, 0);
    TEST_ASSERT_TRUE(session.due(3500));
    session.take(3500, second);
    TEST_ASSERT_EQUAL(3, second.points);
    TEST_ASSERT_EQUAL_UINT32(1000, second.point[0].atMs);
}

static void test_the_last_report_carries_everything_up_to_the_end() {
    Session session;
    session.begin(kId, session_report::intervalMs(10), pointAt(0, 0));
    TEST_ASSERT_EQUAL(1, run(session, 0, 7340, sine, always).size());
    TEST_ASSERT_FALSE(session.due(7340));
    const uint32_t last = 7330;
    session.end();
    TEST_ASSERT_TRUE(session.due(7340));
    session_report::Report report;
    session.take(9000, report);
    TEST_ASSERT_TRUE(report.last);
    TEST_ASSERT_EQUAL(8, report.points);  // 1 to 7 s, and the end
    TEST_ASSERT_EQUAL_UINT32(last, report.point[7].atMs);
    TEST_ASSERT_UINT32_WITHIN(200, last, report.counts.playingMs);
    TEST_ASSERT_EQUAL_UINT32(9000, report.sentMs);
}

static void test_the_last_report_has_a_point_even_right_after_another() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    session_report::Report report;
    session.take(0, report);
    session.sent(report, 0);
    session.end();
    session.take(5, report);
    TEST_ASSERT_TRUE(report.last);
    TEST_ASSERT_EQUAL(1, report.points);
    TEST_ASSERT_EQUAL_UINT32(0, report.point[0].atMs);
}

// A play without any connection is reported when it is over: all its counts,
// and no curve made of its last seconds.
static void test_a_play_without_a_connection_is_reported_at_its_end() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    TEST_ASSERT_EQUAL(0, run(session, 0, 600000, sine, never).size());
    session.end();
    session_report::Report report;
    session.take(640000, report);
    TEST_ASSERT_TRUE(report.last);
    TEST_ASSERT_EQUAL(1, report.points);
    TEST_ASSERT_EQUAL_UINT32(599990, report.point[0].atMs);
    TEST_ASSERT_UINT32_WITHIN(300, 600000, report.counts.playingMs);
    TEST_ASSERT_UINT32_WITHIN(2, 1199, report.counts.strokes);
    TEST_ASSERT_EQUAL_UINT32(0, report.beganMs);
    TEST_ASSERT_EQUAL_UINT32(640000, report.sentMs);
}

// That one point is from the end, when it had slowed down. So the OSSM counts how
// fast it went. A Speed that somebody only turned to while it stood still is no
// speed it moved at, and a pattern's own pause takes nothing away.
static void test_a_play_without_a_connection_keeps_its_top_speed() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    const auto play = [&session](uint32_t from, uint32_t to, uint8_t speed, bool moves) {
        for (uint32_t now = from; now < to; now += 10) {
            Point point = pointAt(now, moves ? sine(now) : 0);
            point.speed = speed;
            session.look(point);
        }
    };
    play(0, 2000, 100, false);
    play(2000, 40000, 80, true);
    play(40000, 58000, 30, true);
    play(58000, 60000, 0, false);
    session.end();
    session_report::Report report;
    session.take(70000, report);
    TEST_ASSERT_EQUAL(1, report.points);
    TEST_ASSERT_EQUAL(0, report.point[0].speed);
    TEST_ASSERT_EQUAL(80, report.counts.topSpeed);
}

// Sends the last report whenever it is due, and says how often that was. Every
// one has to tell the same.
static size_t lastReports(Session &session, uint32_t &now, uint32_t until) {
    size_t times = 0;
    session_report::Report first, again;
    for (; now < until && !session.done(); now += 100) {
        if (!session.due(now)) continue;
        session.take(now, again);
        if (times++ == 0) first = again;
        TEST_ASSERT_TRUE(again.last);
        TEST_ASSERT_TRUE(session.is(again));
        TEST_ASSERT_EQUAL_UINT32(now, again.sentMs);
        TEST_ASSERT_EQUAL_UINT32(first.counts.playingMs, again.counts.playingMs);
        TEST_ASSERT_EQUAL_UINT32(first.counts.strokes, again.counts.strokes);
        TEST_ASSERT_TRUE(first.counts.pathHundredths == again.counts.pathHundredths);
        TEST_ASSERT_EQUAL(first.points, again.points);
        for (uint8_t n = 0; n < first.points; n++)
            TEST_ASSERT_EQUAL_UINT32(first.point[n].atMs, again.point[n].atMs);
        session.sent(again, now);
        TEST_ASSERT_FALSE(session.due(now + 29900));
    }
    return times;
}

// The broker has the last report, but it can still get lost on the way to the
// dashboard, for minutes at a time, and no later one makes up for it.
static void test_the_last_report_goes_out_again_for_a_while() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    run(session, 0, 21500, sine, always);
    TEST_ASSERT_FALSE(session.done());
    session.end();
    uint32_t now = 21500;
    TEST_ASSERT_EQUAL(33, lastReports(session, now, 7200000));
    TEST_ASSERT_TRUE(session.done());
    TEST_ASSERT_EQUAL_UINT32(21500 + 16 * 60000 + 100, now);
}

// The next play may cost the connection for longer than the repeats take. That
// time does not count.
static void test_time_without_a_connection_uses_up_no_repeat() {
    Session session;
    session.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    run(session, 0, 60000, sine, never);
    session.end();
    uint32_t now = 60000;
    TEST_ASSERT_EQUAL(2, lastReports(session, now, 100000));
    TEST_ASSERT_FALSE(session.done());
    now = 1200000;
    TEST_ASSERT_EQUAL(31, lastReports(session, now, 7200000));
    TEST_ASSERT_TRUE(session.done());
    TEST_ASSERT_EQUAL_UINT32(1200000 + 30 * 30000 + 100, now);
}

// A mode somebody opened and closed again is no session to look back at. With a
// connection the dashboard knows of it from the first moment, and then it gets
// its end, too.
static float still(uint32_t) { return 12.0f; }
static void test_a_mode_that_was_only_opened_is_left_out() {
    Session unheard;
    unheard.begin(kId, session_report::intervalMs(2), pointAt(0, 12));
    run(unheard, 0, 60000, still, never);
    TEST_ASSERT_TRUE(unheard.empty());

    Session heard;
    heard.begin(kId, session_report::intervalMs(2), pointAt(0, 12));
    TEST_ASSERT_TRUE(run(heard, 0, 60000, still, always).size() > 0);
    TEST_ASSERT_FALSE(heard.empty());

    Session played;
    played.begin(kId, session_report::intervalMs(2), pointAt(0, 0));
    run(played, 0, 1000, sine, never);
    TEST_ASSERT_FALSE(played.empty());
}

// The message as the dashboard's function reads it.
static void test_the_message_is_the_state_with_counts_and_points() {
    StateJsonInput input;
    input.timestamp = 4294967295u;
    input.state = "strokeEngine.idle";
    input.speed = input.stroke = input.sensation = input.depth = input.buffer = 100;
    input.pattern = 6;
    input.position = -163.3f;
    input.sessionId = kId;
    input.firmwareProvenanceId = "0123456789012345678901234567890123456789012";
    input.isPaired = true;
    input.targetVersion = "1.0.255";
    input.hat = true;
    const String state = buildStateJson(input, false);

    session_report::Report report;
    report.counts.playingMs = 4294967295u;
    report.counts.strokes = 4294967295u;
    report.counts.pathHundredths = 8640000000ull;  // a day at full speed: 86.4 km
    report.counts.topSpeed = 100;
    report.points = session_report::kMostPoints;
    for (uint8_t n = 0; n < report.points; n++) {
        report.point[n] = pointAt(4294966295u + n * 100, n % 2 ? -163.3f : 0.05f);
        report.point[n].speed = report.point[n].stroke = 100;
        report.point[n].sensation = report.point[n].depth = 100;
        report.point[n].pattern = 6;
    }
    // The clock has started over since the session began and the points were
    // taken.
    report.sentMs = 100;
    report.beganMs = 101;
    std::vector<char> out(state.length() + session_report::kReportRoom);
    const size_t length = session_report::addToState(out.data(), out.size(), state.c_str(), report);
    TEST_ASSERT_TRUE(length > 0);
    // With its topic it goes out in one piece of the message buffer.
    TEST_ASSERT_TRUE(length < 900);

    JsonDocument read;
    TEST_ASSERT_TRUE(deserializeJson(read, out.data(), length) == DeserializationError::Ok);
    TEST_ASSERT_EQUAL_STRING(kId, read["sessionId"].as<const char *>());
    TEST_ASSERT_EQUAL_UINT32(4294967295u, read["counts"]["ageMs"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(201, read["ageMs"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(4294967295u, read["counts"]["playingMs"].as<uint32_t>());
    TEST_ASSERT_EQUAL_UINT32(4294967295u, read["counts"]["strokes"].as<uint32_t>());
    TEST_ASSERT_TRUE(read["counts"]["pathMm"].as<double>() == 86400000.0);
    TEST_ASSERT_EQUAL(100, read["counts"]["topSpeed"].as<int>());
    const JsonArrayConst earlier = read["earlier"].as<JsonArrayConst>();
    TEST_ASSERT_EQUAL(session_report::kMostPoints - 1, earlier.size());
    TEST_ASSERT_EQUAL_UINT32(4294966295u, earlier[0][0].as<uint32_t>());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.05f, earlier[0][1].as<float>());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -163.3f, earlier[1][1].as<float>());
    for (int field = 2; field < 6; field++) TEST_ASSERT_EQUAL(100, earlier[1][field].as<int>());
    TEST_ASSERT_EQUAL(6, earlier[1][6].as<int>());

    // One point needs no list, and a message that does not fit is none.
    report.points = 1;
    const size_t shorter = session_report::addToState(out.data(), out.size(), state.c_str(), report);
    TEST_ASSERT_TRUE(shorter > 0 && shorter < length);
    TEST_ASSERT_TRUE(deserializeJson(read, out.data(), shorter) == DeserializationError::Ok);
    TEST_ASSERT_TRUE(read["earlier"].isNull());
    TEST_ASSERT_EQUAL(0, session_report::addToState(out.data(), shorter, state.c_str(), report));
    TEST_ASSERT_EQUAL(0, session_report::addToState(out.data(), 10, state.c_str(), report));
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
    RUN_TEST(test_a_lost_connection_costs_only_points);
    RUN_TEST(test_a_slow_message_loses_no_point);
    RUN_TEST(test_the_last_report_carries_everything_up_to_the_end);
    RUN_TEST(test_the_last_report_has_a_point_even_right_after_another);
    RUN_TEST(test_the_last_report_goes_out_again_for_a_while);
    RUN_TEST(test_time_without_a_connection_uses_up_no_repeat);
    RUN_TEST(test_a_play_without_a_connection_is_reported_at_its_end);
    RUN_TEST(test_a_play_without_a_connection_keeps_its_top_speed);
    RUN_TEST(test_a_mode_that_was_only_opened_is_left_out);
    RUN_TEST(test_the_message_is_the_state_with_counts_and_points);
    return UNITY_END();
}
