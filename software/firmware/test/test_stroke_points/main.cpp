// The nearest and the deepest point of the stroke (stroke_points_logic.h).

#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "stroke_points_logic.h"

using namespace stroke_points;

void setUp() {}
void tearDown() {}

namespace {
constexpr float railMm = 240;
constexpr float keepoutMm = 6;
const float reach = strokeEngineReach(railMm, keepoutMm);  // 95 %

std::mt19937 generator(20261224);
float pick(float from, float to) { return std::uniform_real_distribution<float>(from, to)(generator); }

Travel placed(Mode mode, Point point, float value, Travel travel) {
    TEST_ASSERT_TRUE(place(mode, point, value, reach, travel));
    return travel;
}
void assertPoints(Mode mode, float nearest, float deepest, Travel travel) {
    const Points at = pointsOf(mode, travel, reach);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, nearest, at.nearest);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, deepest, at.deepest);
}
}  // namespace

// ------------------------------------------------- reading Depth and Stroke

void test_the_points_say_where_each_mode_goes() {
    assertPoints(Mode::StrokeEngine, 30, 70, {40, 70});
    // A Stroke longer than Depth: the engine stops at the near end.
    assertPoints(Mode::StrokeEngine, 0, 10, {50, 10});
    // Stroke Engine cuts Depth 100 to 95 % of this rail and strokes from there.
    assertPoints(Mode::StrokeEngine, 55, 100, {40, 100});
    // In Streaming, Stroke is a share of Depth.
    assertPoints(Mode::Streaming, 35, 70, {50, 70});
    assertPoints(Mode::Streaming, 0, 70, {100, 70});
    assertPoints(Mode::SimplePenetration, 0, 40, {40, 50});
}

// ------------------------------------------------------- setting one point

void test_one_point_moves_and_the_other_stays() {
    for (const Mode mode : {Mode::StrokeEngine, Mode::Streaming}) {
        Travel travel{50, 60};
        travel = placed(mode, Point::Deepest, 60, travel);
        travel = placed(mode, Point::Nearest, 20, travel);
        assertPoints(mode, 20, 60, travel);
        for (float deepest : {90.0f, 45.0f, 100.0f, 23.0f, 60.0f}) {
            travel = placed(mode, Point::Deepest, deepest, travel);
            assertPoints(mode, 20, deepest, travel);
        }
        for (float nearest : {0.0f, 57.0f, 20.0f, 33.0f}) {
            travel = placed(mode, Point::Nearest, nearest, travel);
            assertPoints(mode, nearest, 60, travel);
        }
    }
}

void test_whole_percents_stay_whole_after_many_turns() {
    for (const Mode mode : {Mode::StrokeEngine, Mode::Streaming}) {
        Travel travel{50, 50};
        travel = placed(mode, Point::Nearest, 17, placed(mode, Point::Deepest, 50, travel));
        for (int turn = 0; turn < 2000; ++turn) {
            // The knob turns the deepest point up and down, percent by percent.
            travel = placed(mode, Point::Deepest, 30 + std::abs(turn % 120 - 60), travel);
            assertPoints(mode, 17, 30 + std::abs(turn % 120 - 60), travel);
        }
    }
}

void test_the_points_stop_two_percent_before_each_other() {
    for (const Mode mode : {Mode::StrokeEngine, Mode::Streaming}) {
        Travel travel = placed(mode, Point::Nearest, 40, placed(mode, Point::Deepest, 60, {50, 50}));
        assertPoints(mode, 58, 60, placed(mode, Point::Nearest, 90, travel));
        assertPoints(mode, 58, 60, placed(mode, Point::Nearest, 59, travel));
        assertPoints(mode, 40, 42, placed(mode, Point::Deepest, 5, travel));
        assertPoints(mode, 40, 42, placed(mode, Point::Deepest, 40, travel));
    }
    // At the far end there is room for both on the way that the engine has.
    const Travel far = placed(Mode::StrokeEngine, Point::Nearest, 100, {50, 100});
    assertPoints(Mode::StrokeEngine, reach - minGap, 100, far);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, minGap, far.stroke);
}

void test_the_nearest_point_never_pushes_the_deepest_one_deeper() {
    // Depth 1 leaves no room for the gap: the nearest point stays at 0.
    for (const Mode mode : {Mode::StrokeEngine, Mode::Streaming}) {
        for (float depth : {0.0f, 1.0f, 2.0f}) {
            const Travel travel = placed(mode, Point::Nearest, 80, {0, depth});
            TEST_ASSERT_EQUAL_FLOAT(depth, travel.depth);
            assertPoints(mode, 0, depth, travel);
        }
    }
}

// Whatever the two settings are and whichever point is set: valid settings,
// the gap kept, the other point where it was unless it had to make room.
void test_any_point_on_any_travel_gives_a_valid_travel() {
    for (const Mode mode : {Mode::StrokeEngine, Mode::Streaming}) {
        for (int run = 0; run < 200000; ++run) {
            const Travel before{pick(0, 100), pick(0, 100)};
            const Points was = pointsOf(mode, before, reach);
            const Point point = run % 2 ? Point::Nearest : Point::Deepest;
            const float value = pick(-20, 120);
            const Travel after = placed(mode, point, value, before);
            TEST_ASSERT_TRUE(after.stroke >= 0 && after.stroke <= 100);
            TEST_ASSERT_TRUE(after.depth >= 0 && after.depth <= 100);
            const Points is = pointsOf(mode, after, reach);
            TEST_ASSERT_TRUE(is.nearest <= is.deepest);
            if (point == Point::Nearest) {
                TEST_ASSERT_EQUAL_FLOAT(before.depth, after.depth);
            } else {
                TEST_ASSERT_TRUE(is.nearest <= was.nearest + 0.02f);
                if (was.nearest <= reach - minGap) TEST_ASSERT_FLOAT_WITHIN(0.02f, was.nearest, is.nearest);
            }
            if (after.depth >= minGap) TEST_ASSERT_TRUE(is.deepest - is.nearest >= minGap - 0.03f);
        }
    }
}

void test_simple_penetration_has_a_deepest_point_only() {
    Travel travel{0, 50};
    TEST_ASSERT_FALSE(place(Mode::SimplePenetration, Point::Nearest, 10, reach, travel));
    TEST_ASSERT_EQUAL_FLOAT(0, travel.stroke);
    TEST_ASSERT_TRUE(place(Mode::SimplePenetration, Point::Deepest, 35, reach, travel));
    TEST_ASSERT_EQUAL_FLOAT(35, travel.stroke);
    TEST_ASSERT_EQUAL_FLOAT(50, travel.depth);
}

void test_a_mode_without_a_travel_changes_nothing() {
    // Depth and Stroke mean something else in Pressure Hold.
    for (const Point point : {Point::Nearest, Point::Deepest}) {
        Travel travel{50, 25};
        TEST_ASSERT_FALSE(has(Mode::None, point));
        TEST_ASSERT_FALSE(place(Mode::None, point, 80, reach, travel));
        TEST_ASSERT_FALSE(place(Mode::StrokeEngine, point, NAN, reach, travel));
        TEST_ASSERT_EQUAL_FLOAT(50, travel.stroke);
        TEST_ASSERT_EQUAL_FLOAT(25, travel.depth);
    }
}

void test_a_rail_that_was_not_measured_counts_as_whole() {
    TEST_ASSERT_EQUAL_FLOAT(100, strokeEngineReach(0, keepoutMm));
    TEST_ASSERT_EQUAL_FLOAT(100, strokeEngineReach(NAN, keepoutMm));
    TEST_ASSERT_EQUAL_FLOAT(95, reach);
}

// -------------------------------------------- how the machine's travel follows

void test_an_end_comes_closer_at_once_and_moves_away_slowly() {
    // Deeper: 5 mm a step. The nearest point does not move meanwhile.
    Span now = follow({50, 100}, {50, 200}, 5);
    TEST_ASSERT_EQUAL_FLOAT(105, now.deepest);
    TEST_ASSERT_EQUAL_FLOAT(50, now.nearest);
    // Back from deep: at once.
    now = follow({50, 200}, {50, 80}, 5);
    TEST_ASSERT_EQUAL_FLOAT(80, now.deepest);
    TEST_ASSERT_EQUAL_FLOAT(50, now.nearest);
    // The nearest point goes in at once, and back out slowly.
    now = follow({50, 200}, {150, 200}, 5);
    TEST_ASSERT_EQUAL_FLOAT(150, now.nearest);
    now = follow({150, 200}, {50, 200}, 5);
    TEST_ASSERT_EQUAL_FLOAT(145, now.nearest);
    TEST_ASSERT_EQUAL_FLOAT(200, now.deepest);
}

// A remote sends the Depth it knew before the points were set: the whole
// travel moves. It gets deeper slowly and keeps its length on the way.
void test_an_old_depth_from_a_remote_never_jumps_deeper() {
    Span now{20, 60};
    const Span wanted{140, 180};
    for (int step = 1; step <= 24; ++step) {
        now = follow(now, wanted, 5);
        TEST_ASSERT_EQUAL_FLOAT(60 + 5 * step, now.deepest);
        TEST_ASSERT_EQUAL_FLOAT(20 + 5 * step, now.nearest);
    }
    // And back past its own nearest point: at once, with its length.
    now = follow(now, {20, 60}, 5);
    TEST_ASSERT_EQUAL_FLOAT(20, now.nearest);
    TEST_ASSERT_EQUAL_FLOAT(60, now.deepest);
}

void test_any_change_stays_between_the_old_and_the_new_travel_and_arrives() {
    for (int run = 0; run < 20000; ++run) {
        const auto any = [] {
            const float a = pick(0, 228), b = pick(0, 228);
            return Span{std::min(a, b), std::max(a, b)};
        };
        Span now = any();
        const Span old = now, wanted = any();
        const float most = pick(1, 10);
        int steps = 0;
        for (; now.nearest != wanted.nearest || now.deepest != wanted.deepest; ++steps) {
            const Span before = now;
            now = follow(now, wanted, most);
            TEST_ASSERT_TRUE(now.nearest <= now.deepest + 0.001f);
            TEST_ASSERT_TRUE(now.nearest >= std::min(old.nearest, wanted.nearest) - 0.001f);
            TEST_ASSERT_TRUE(now.deepest <= std::max(old.deepest, wanted.deepest));
            TEST_ASSERT_TRUE(now.deepest <= before.deepest + most);
            TEST_ASSERT_TRUE(steps < 400);
        }
    }
}

void test_a_long_sleep_does_not_make_up_for_the_way() {
    Glide glide;
    glide.start({0, 20}, 1000);
    TEST_ASSERT_EQUAL_FLOAT(30, glide.step({0, 200}, 60000, growMmPerSecond).deepest);
    TEST_ASSERT_EQUAL_FLOAT(35, glide.step({0, 200}, 60050, growMmPerSecond).deepest);
    // The clock wraps after 49 days.
    glide.start({0, 20}, 0xfffffff0u);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 25, glide.step({0, 200}, 34, growMmPerSecond).deepest);
}

void test_stroke_engine_gets_the_travel_it_had_from_depth_and_stroke() {
    Span span = strokeEngineSpan({40, 70}, railMm, keepoutMm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 72, span.nearest);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 168, span.deepest);
    // Depth 100 is cut to what the engine has.
    span = strokeEngineSpan({40, 100}, railMm, keepoutMm);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 228, span.deepest);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 132, span.nearest);
}

// ------------------------------------------------------------- Streaming

// A script plays while both points are set at any moment, and an old client
// sends its own Depth and Stroke in between. No point of the script lands
// outside the old and the new travel, and none is further out than 100 mm/s
// allow.
void test_no_streamed_point_leaves_the_old_and_the_new_travel() {
    constexpr float stepsPerMm = 20, railSteps = railMm * stepsPerMm;
    for (int run = 0; run < 300; ++run) {
        Travel travel{50, 50};
        StreamTravel stream;
        uint32_t now = 500;
        stream.pass(travel, false, railSteps, stepsPerMm, now);
        int32_t shallow = stream.nearest(), deep = stream.nearest() + stream.length();
        int32_t lastDeepest = deep;
        for (int pass = 0; pass < 6000; ++pass) {
            const auto wantedNow = [&] {
                const int32_t length = streaming_logic::calculateMaxStroke(travel.stroke, travel.depth, railSteps);
                const int32_t nearest = streaming_logic::calculateDepthOffset(railSteps, length, travel.depth);
                return std::pair<int32_t, int32_t>(nearest, nearest + length);
            };
            if (pick(0, 1) < 0.002f) {
                // From here on: between where the travel is and the new one.
                if (pick(0, 1) < 0.8f) place(Mode::Streaming, run % 2 ? Point::Nearest : Point::Deepest, pick(0, 100), 100, travel);
                else travel = {std::round(pick(0, 100)), std::round(pick(0, 100))};
                shallow = std::min(stream.nearest(), wantedNow().first);
                deep = std::max(stream.nearest() + stream.length(), wantedNow().second);
            }
            ++now;
            stream.pass(travel, true, railSteps, stepsPerMm, now);
            const int32_t deepest = stream.nearest() + stream.length();
            TEST_ASSERT_TRUE(stream.length() >= 0);
            TEST_ASSERT_TRUE(deepest - lastDeepest <= 3);  // 0.1 mm a pass is 2 steps
            lastDeepest = deepest;
            const int32_t target = -streaming_logic::scaleStreamPosition(static_cast<int>(pick(0, 101)),
                                                                         stream.length(), stream.nearest());
            TEST_ASSERT_TRUE(target >= shallow - 1);
            TEST_ASSERT_TRUE(target <= deep + 1);
            TEST_ASSERT_TRUE(target >= 0 && target <= railSteps);
        }
    }
}

// Without the points, every streamed point lands where it always did.
void test_streaming_with_depth_and_stroke_is_unchanged() {
    constexpr float railSteps = railMm * 20;
    StreamTravel stream;
    uint32_t now = 0;
    for (int depth = 0; depth <= 100; depth += 7) {
        for (int stroke = 0; stroke <= 100; stroke += 9) {
            stream.pass({static_cast<float>(stroke), static_cast<float>(depth)}, false, railSteps, 20, ++now);
            const int32_t length = streaming_logic::calculateMaxStroke(stroke, depth, railSteps);
            TEST_ASSERT_EQUAL_INT32(length, stream.length());
            TEST_ASSERT_EQUAL_INT32(streaming_logic::calculateDepthOffset(railSteps, length, depth),
                                    stream.nearest());
        }
    }
}

// The play screen's knob counts whole percent. A travel that a remote's points
// made must not count as a turn of the knob, or the OSSM would write it back
// rounded and the nearest point would move.
void test_a_point_between_two_percent_is_no_turn_of_the_knob() {
    int between = 0;
    for (float reach : {92.6f, 100.0f}) {
        for (int nearest = 0; nearest <= 98; ++nearest) {
            Travel travel{50, 100};
            TEST_ASSERT_TRUE(place(Mode::StrokeEngine, Point::Nearest, nearest, reach, travel));
            between += travel.stroke != std::round(travel.stroke);
            for (float value : {travel.stroke, travel.depth}) {
                const auto encoder = static_cast<int16_t>(knobPercent(value));  // AiEsp32RotaryEncoder
                TEST_ASSERT_EQUAL_FLOAT(knobPercent(value), encoder);
                TEST_ASSERT_FLOAT_WITHIN(0.5f, value, encoder);
            }
        }
    }
    TEST_ASSERT_GREATER_THAN(50, between);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_points_say_where_each_mode_goes);
    RUN_TEST(test_one_point_moves_and_the_other_stays);
    RUN_TEST(test_whole_percents_stay_whole_after_many_turns);
    RUN_TEST(test_the_points_stop_two_percent_before_each_other);
    RUN_TEST(test_the_nearest_point_never_pushes_the_deepest_one_deeper);
    RUN_TEST(test_any_point_on_any_travel_gives_a_valid_travel);
    RUN_TEST(test_simple_penetration_has_a_deepest_point_only);
    RUN_TEST(test_a_mode_without_a_travel_changes_nothing);
    RUN_TEST(test_a_rail_that_was_not_measured_counts_as_whole);
    RUN_TEST(test_an_end_comes_closer_at_once_and_moves_away_slowly);
    RUN_TEST(test_an_old_depth_from_a_remote_never_jumps_deeper);
    RUN_TEST(test_any_change_stays_between_the_old_and_the_new_travel_and_arrives);
    RUN_TEST(test_a_long_sleep_does_not_make_up_for_the_way);
    RUN_TEST(test_stroke_engine_gets_the_travel_it_had_from_depth_and_stroke);
    RUN_TEST(test_no_streamed_point_leaves_the_old_and_the_new_travel);
    RUN_TEST(test_streaming_with_depth_and_stroke_is_unchanged);
    RUN_TEST(test_a_point_between_two_percent_is_no_turn_of_the_knob);
    return UNITY_END();
}
