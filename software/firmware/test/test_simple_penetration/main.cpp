#include "mode.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

#include "unity.h"

void setUp() {}
void tearDown() {}

namespace {
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;
constexpr double strokeMm = 160;

// Simple Penetration, and how far the carriage went on both sides.
struct Mode : ossm::SimplePenetration {
    explicit Mode(double mm = strokeMm) : SimplePenetration(mm) {}
    Mode(double mm, double percent) : SimplePenetration(mm, percent) {}
    double least = 0, most = 0;
    void run(double ms) {
        for (double t = 0; t < ms; ++t) {
            ossm::runMs(1);
            least = std::min(least, ossm::outMm());
            most = std::max(most, ossm::outMm());
        }
    }
    // How long until the carriage is past `mm`, on its way out or back.
    double msUntil(double mm, bool out, double atMost = 20000) {
        double ms = 0;
        while (ms < atMost && (out ? ossm::outMm() < mm - oneStep : ossm::outMm() > mm + oneStep)) {
            run(1);
            ++ms;
        }
        return ms;
    }
    double speedMmS() {
        const double from = ossm::outMm();
        run(50);
        return (ossm::outMm() - from) * 1000 / 50;
    }
};
}  // namespace

// ------------------------------- a stroke on its way takes the speed set now

// PlayControls reads the knob 20 times a second. A turn from 0 passes 1 %
// first, and the stroke starts there: 10 mm/s, 16 s for the whole way.
void test_first_stroke_follows_the_knob_up() {
    Mode mode;
    double ms = 0;
    for (; ms < 5000 && mode.most < strokeMm - oneStep; ms += 50) {
        mode.speed(std::min(50.0, 25 * ms / 1000));
        mode.run(50);
    }
    TEST_ASSERT_LESS_THAN_DOUBLE(1500, ms);
}

void test_stroke_on_its_way_gets_faster_and_slower() {
    Mode mode;
    mode.speed(1.1);
    mode.run(1500);
    TEST_ASSERT_DOUBLE_WITHIN(1, 11, mode.speedMmS());
    for (double percent : {10.0, 3.0, 20.0}) {
        mode.speed(percent);
        mode.run(150);
        TEST_ASSERT_DOUBLE_WITHIN(2, 10 * percent, mode.speedMmS());
    }
}

// Less than a tenth waits for the next stroke.
void test_noise_of_the_knob_changes_nothing() {
    double ms[2] = {};
    for (int noisy = 0; noisy < 2; ++noisy) {
        Mode mode;
        for (; mode.strokes() < 3 && ms[noisy] < 20000; ms[noisy] += 50) {
            mode.speed(10 + noisy * (static_cast<int>(ms[noisy] / 50) % 2 ? 0.1 : -0.1));
            mode.run(50);
        }
    }
    TEST_ASSERT_DOUBLE_WITHIN(ms[0] * 0.015, ms[0], ms[1]);
}

// ------------------------------------------- and still ends exactly in place

// The brake of 1 % would need 50 m from 1000 mm/s.
void test_strokes_end_in_place_when_the_speed_drops_and_comes_back() {
    for (double fast : {100.0, 40.0, 10.0}) {
        for (double slow : {1.0, 4.0}) {
            for (bool out : {true, false}) {
                for (double at : {0.02, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.98}) {
                    char where[80];
                    std::snprintf(where, sizeof where, "%.0f %%, then %.0f %% at %.0f %% of the way %s", fast, slow,
                                  at * 100, out ? "out" : "back");
                    Mode mode;
                    mode.speed(fast);
                    if (!out) mode.msUntil(strokeMm, true);
                    mode.msUntil(out ? strokeMm * at : strokeMm * (1 - at), out);
                    mode.speed(slow);
                    mode.run(200);
                    mode.speed(fast);
                    TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(20000, mode.msUntil(out ? strokeMm : 0, out), where);
                    TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(20000, mode.msUntil(out ? 0 : strokeMm, !out), where);
                    TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, strokeMm, mode.most, where);
                    TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 0, mode.least, where);
                }
            }
        }
    }
}

// The last step of a stroke that brakes softly lasts some ms. The next stroke's
// brake, softer still, would come before its end and carry the carriage on.
void test_softer_brake_waits_for_the_last_step() {
    for (double before : {2.0, 3.0, 4.0, 5.0, 6.0}) {
        for (double at : {20.0, 20.7, 21.4, 22.1, 22.8, 23.5}) {
            char where[80];
            std::snprintf(where, sizeof where, "%.0f %%, then 1 %% at %.1f of 30 mm", before, at);
            Mode mode(30);
            mode.speed(before);
            mode.msUntil(at, true);
            mode.speed(1);
            mode.msUntil(30, true);
            mode.run(200);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 30, mode.most, where);
        }
    }
}

// A stroke that began at 80 % brakes from 200 mm/s within 3 ms, hardly more
// than the pulse library plans at a time.
void test_hard_brake_is_not_planned_anew_at_the_very_end() {
    for (double left = 0.5; left < 4; left += 0.1) {
        char where[80];
        std::snprintf(where, sizeof where, "80 %%, 20 %%, then 100 %% with %.1f of 60 mm left", left);
        Mode mode(60);
        mode.speed(80);
        mode.msUntil(15, true);
        mode.speed(20);
        mode.msUntil(60 - left, true);
        mode.speed(100);
        mode.run(60);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 60, mode.most, where);
    }
}

// The speed, a speed of 0, and what the motor protection allows, at any moment.
void test_strokes_stay_in_place_whatever_the_speed_does() {
    std::mt19937 random(20261224);
    const auto pick = [&](double from, double to) { return std::uniform_real_distribution<double>(from, to)(random); };
    for (int session = 0; session < 40; ++session) {
        Mode mode;
        mode.speed(pick(1, 100));
        for (int t = 0; t < 8000; ++t) {
            if (pick(0, 1) < 0.004) mode.speed(pick(0, 1) < 0.2 ? 0 : pick(0, 1) < 0.4 ? pick(1, 5) : pick(5, 100));
            if (pick(0, 1) < 0.002)
                ossm::protect(static_cast<float>(pick(0.4, 1)), pick(0, 1) < 0.5 ? pick(200, 900) : 0);
            mode.run(1);
        }
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, strokeMm, mode.most);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, mode.least);
    }
}

// A session may have its speed only later, or in its first pass already.
void test_session_begins_at_the_retracted_end() {
    for (double percent : {0.0, 5.0}) {
        {
            Mode last;
            last.speed(50);
            last.msUntil(strokeMm / 2, true);
        }
        const double leftAt = ossm::outMm();
        TEST_ASSERT_DOUBLE_WITHIN(5, strokeMm / 2, leftAt);
        Mode mode(20, percent);
        mode.speed(5);
        mode.msUntil(0, false);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, ossm::outMm());
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(leftAt, mode.most);
        mode.most = 0;
        mode.run(3000);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 20, mode.most);
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, mode.least);
    }
}

// ------------------------------------- a smaller Stroke counts at once too

// How far a stroke of this speed goes on when it ends early: 5 mm of brake, a
// little more under the motor protection, and what the pulse library planned.
double brakeMm(double percent) { return 5.5 + 10 * percent * 0.021; }

void test_smaller_stroke_ends_the_stroke_on_its_way() {
    for (double percent : {2.0, 10.0, 40.0, 100.0}) {
        for (double at : {10.0, 40.0, 60.0, 100.0}) {
            char where[80];
            std::snprintf(where, sizeof where, "%.0f %%, 80 of 160 mm at %.0f mm", percent, at);
            Mode mode;
            mode.speed(percent);
            mode.msUntil(at, true);
            mode.stroke(50);
            mode.most = 0;
            mode.msUntil(0, false);
            const double most = at + brakeMm(percent) < 80 ? 80 : at + brakeMm(percent);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(most + oneStep, mode.most, where);
            // From here on every stroke ends exactly there.
            mode.most = 0;
            mode.msUntil(80, true);
            mode.msUntil(0, false);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 80, mode.most, where);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 0, mode.least, where);
        }
    }
}

// Past the new end the carriage turns around, and does not halt at it.
void test_stroke_past_the_smaller_one_turns_around() {
    Mode mode;
    mode.speed(20);
    mode.msUntil(100, true);
    mode.stroke(30);
    mode.msUntil(60, false);
    TEST_ASSERT_DOUBLE_WITHIN(5, -200, mode.speedMmS());
    TEST_ASSERT_DOUBLE_WITHIN(5, -200, mode.speedMmS());
}

void test_smaller_stroke_counts_after_a_pause() {
    for (double percent : {2.0, 10.0, 40.0, 100.0}) {
        for (double stroke : {0.0, 10.0, 50.0}) {
            char where[80];
            std::snprintf(where, sizeof where, "%.0f %%, a pause, then %.0f %% of 160 mm", percent, stroke);
            Mode mode;
            mode.speed(percent);
            mode.msUntil(40, true);
            mode.speed(0);
            mode.run(1000);
            const double stoodAt = ossm::outMm();
            mode.stroke(stroke);
            mode.run(500);
            TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(stoodAt, ossm::outMm(), where);
            mode.speed(percent);
            mode.most = 0;
            mode.run(1000);
            mode.msUntil(0, false);
            mode.run(3 * strokeMm / percent * 100);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, std::max(stoodAt, strokeMm * stroke / 100), mode.most, where);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 0, mode.least, where);
        }
    }
}

void test_larger_stroke_counts_from_the_next_one() {
    Mode mode;
    mode.stroke(25);
    mode.speed(10);
    mode.msUntil(20, true);
    mode.stroke(100);
    mode.msUntil(40, true);
    mode.msUntil(0, false);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 40, mode.most);
    mode.msUntil(strokeMm, true);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, strokeMm, ossm::outMm());
}

// The way back stays as it is, and so does the brake of a stroke that began
// faster than the speed set now.
void test_smaller_stroke_keeps_the_brake_of_the_stroke() {
    Mode mode;
    mode.speed(60);
    mode.msUntil(50, true);
    mode.speed(3);
    mode.run(2);
    mode.stroke(40);
    mode.msUntil(0, false);
    TEST_ASSERT_LESS_THAN_DOUBLE(50 + 1.2 * 2 + brakeMm(60), mode.most);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, mode.least);
}

// New settings count on the way back: 600 mm/s before, 30 after.
void test_way_back_begins_at_the_speed_that_is_set() {
    for (double end : {0.0, 16.0, 90.0, 99.0, 101.0, 103.0, 105.0}) {
        char where[80];
        std::snprintf(where, sizeof where, "60 %%, then 3 %% and an end at %.0f mm at 100 mm", end);
        Mode mode;
        mode.speed(60);
        mode.msUntil(100, true);
        mode.speed(3);
        mode.stroke(end / strokeMm * 100);
        mode.run(60);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(100 + brakeMm(60), mode.most, where);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(0.06 * 30, mode.most, ossm::outMm(), where);
        mode.run(400);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(1.5, -30, mode.speedMmS(), where);
        mode.msUntil(0, false);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 0, mode.least, where);
    }
}

// The brake may be too long for an end just ahead. The pulse library may plan
// two steps back before the loop looks again.
void test_way_back_is_slow_from_its_first_steps() {
    for (double percent : {30.0, 60.0, 100.0}) {
        for (double end = 100; end <= 125; end += 0.5) {
            char where[80];
            std::snprintf(where, sizeof where, "%.0f %%, then 3 %% and an end at %.1f mm at 100 mm", percent, end);
            Mode mode;
            mode.speed(percent);
            mode.msUntil(100, true);
            mode.speed(3);
            mode.stroke(end / strokeMm * 100);
            double tooFastMm = 0;
            for (int ms = 0; ms < 100; ++ms) {
                const double before = ossm::outMm();
                mode.run(1);
                if (before - ossm::outMm() > oneStep) tooFastMm += before - ossm::outMm();
            }
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(2 * oneStep, tooFastMm, where);
        }
    }
}

// Stroke, the speed, a speed of 0 and what the motor protection allows, at any
// moment: never further out than what is set, or than the brake lets it.
void test_strokes_stay_within_what_is_set_whatever_changes() {
    std::mt19937 random(20261225);
    const auto pick = [&](double from, double to) { return std::uniform_real_distribution<double>(from, to)(random); };
    for (int session = 0; session < 40; ++session) {
        Mode mode;
        double stroke = 100, speed = pick(1, 100), fastest = speed, farthest = strokeMm;
        mode.speed(speed);
        for (int t = 0; t < 8000; ++t) {
            // Some change both at once.
            const bool both = pick(0, 1) < 0.002;
            if (both || pick(0, 1) < 0.004) {
                speed = pick(0, 1) < 0.2 ? 0 : pick(0, 1) < 0.4 ? pick(1, 5) : pick(5, 100);
                fastest = std::max(fastest, speed);
                mode.speed(speed);
            }
            if (both || pick(0, 1) < 0.004) {
                stroke = pick(0, 1) < 0.1 ? 0 : std::floor(pick(1, 101));
                mode.stroke(stroke);
                farthest = std::max(strokeMm * stroke / 100, std::min(farthest, ossm::outMm() + brakeMm(fastest)));
            }
            if (pick(0, 1) < 0.002)
                ossm::protect(static_cast<float>(pick(0.4, 1)), pick(0, 1) < 0.5 ? pick(200, 900) : 0);
            const double before = ossm::outMm();
            mode.run(1);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(farthest + oneStep, ossm::outMm());
            // On its way back within what is set: from here on it stays there.
            if (ossm::outMm() < before && ossm::outMm() <= strokeMm * stroke / 100) farthest = strokeMm * stroke / 100;
        }
        TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, mode.least);
    }
}

// ------------------------------------------------------ what still stops it

void test_speed_0_stops_and_the_stroke_goes_on_with_the_new_speed() {
    Mode mode;
    mode.speed(30);
    mode.run(200);
    mode.speed(0);
    mode.run(200);
    const double at = ossm::outMm();
    mode.run(500);
    TEST_ASSERT_EQUAL_DOUBLE(at, ossm::outMm());
    mode.speed(5);
    mode.run(400);
    TEST_ASSERT_DOUBLE_WITHIN(2, 50, mode.speedMmS());
}

// At 10 % the carriage would have been back here after 1.7 s.
void test_nothing_moves_while_the_carriage_waits_after_the_force_limit() {
    Mode mode;
    mode.speed(10);
    mode.msUntil(strokeMm / 2, true);
    mode.press();
    mode.run(100);
    const double at = ossm::outMm();
    TEST_ASSERT_DOUBLE_WITHIN(5, strokeMm / 2, at);
    for (double percent : {50.0, 2.0, 100.0, 20.0}) {
        mode.speed(percent);
        mode.stroke(percent);
        mode.run(100);
        TEST_ASSERT_EQUAL_DOUBLE(at, ossm::outMm());
    }
    mode.run(1000);
    TEST_ASSERT_EQUAL_DOUBLE(at, ossm::outMm());
    mode.run(400);
    TEST_ASSERT_LESS_THAN_DOUBLE(at, ossm::outMm());
    mode.msUntil(0, false);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, at, mode.most);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 0, mode.least);
}

// The force limit can end a stroke at any moment, also with new settings: the
// carriage goes back, and only then out again.
void test_force_limit_always_takes_the_carriage_back() {
    for (double percent : {5.0, 50.0, 100.0}) {
        for (bool waits : {false, true}) {
            for (int ms = 1; ms <= 60; ms += ms < 10 ? 1 : 5) {
                char where[80];
                std::snprintf(where, sizeof where, "%.0f %%, %d ms after the smaller stroke, waits %d", percent, ms, waits);
                Mode mode;
                mode.speed(percent);
                mode.msUntil(80, true);
                mode.stroke(30);
                mode.run(ms);
                const double at = ossm::outMm(), most = std::max(mode.most, at + 1 + percent * 0.35);
                mode.press(waits);
                mode.stroke(100);
                // It brakes within 40 ms, and goes back at the speed that is set.
                const double back = mode.msUntil(0, false);
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(most, mode.most, where);
                TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(at / (10 * percent) * 1000 + 1000 / percent + 100, back, where);
                mode.msUntil(strokeMm, true);
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, strokeMm, mode.most, where);
                TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 0, mode.least, where);
            }
        }
    }
}

void test_stop_inside_a_pass_wins_over_the_new_speed() {
    Mode mode;
    mode.speed(10);
    mode.run(500);
    mode.stopInNextPass();
    mode.speed(50);
    mode.run(200);
    const double at = ossm::outMm();
    mode.run(500);
    TEST_ASSERT_EQUAL_DOUBLE(at, ossm::outMm());
    TEST_ASSERT_LESS_THAN_DOUBLE(60, at);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_first_stroke_follows_the_knob_up);
    RUN_TEST(test_stroke_on_its_way_gets_faster_and_slower);
    RUN_TEST(test_noise_of_the_knob_changes_nothing);
    RUN_TEST(test_strokes_end_in_place_when_the_speed_drops_and_comes_back);
    RUN_TEST(test_softer_brake_waits_for_the_last_step);
    RUN_TEST(test_hard_brake_is_not_planned_anew_at_the_very_end);
    RUN_TEST(test_strokes_stay_in_place_whatever_the_speed_does);
    RUN_TEST(test_session_begins_at_the_retracted_end);
    RUN_TEST(test_smaller_stroke_ends_the_stroke_on_its_way);
    RUN_TEST(test_stroke_past_the_smaller_one_turns_around);
    RUN_TEST(test_smaller_stroke_counts_after_a_pause);
    RUN_TEST(test_larger_stroke_counts_from_the_next_one);
    RUN_TEST(test_smaller_stroke_keeps_the_brake_of_the_stroke);
    RUN_TEST(test_way_back_begins_at_the_speed_that_is_set);
    RUN_TEST(test_way_back_is_slow_from_its_first_steps);
    RUN_TEST(test_strokes_stay_within_what_is_set_whatever_changes);
    RUN_TEST(test_speed_0_stops_and_the_stroke_goes_on_with_the_new_speed);
    RUN_TEST(test_nothing_moves_while_the_carriage_waits_after_the_force_limit);
    RUN_TEST(test_force_limit_always_takes_the_carriage_back);
    RUN_TEST(test_stop_inside_a_pass_wins_over_the_new_speed);
    return UNITY_END();
}
