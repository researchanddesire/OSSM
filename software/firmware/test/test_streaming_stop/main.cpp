#include "mode.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

#include "unity.h"

void setUp() {}
void tearDown() { ossm::Streaming::leave(); }

namespace {
constexpr double oneStep = 1 / ossm::stepsPerMm + 1e-9;
// The brake takes 40 ms, and the pulse library has some 10 ms planned ahead.
constexpr int stopMs = 60;

// Streaming, and how far the carriage went on both sides.
struct Mode : ossm::Streaming {
    double least = 0, most = 0;
    void run(int ms) {
        for (int i = 0; i < ms; ++i) {
            ossm::runMs(1);
            least = std::min(least, ossm::outMm());
            most = std::max(most, ossm::outMm());
        }
    }
    void expectItStands(const char *message) {
        const double where = ossm::outMm();
        run(1500);
        TEST_ASSERT_EQUAL_DOUBLE_MESSAGE(where, ossm::outMm(), message);
    }
};
}  // namespace

void test_moves_end_where_and_when_the_app_says() {
    Mode mode;
    mode.send(0, 1000);
    mode.send(70, 400);
    mode.run(1010);
    TEST_ASSERT_DOUBLE_WITHIN(1, 100, ossm::outMm());
    mode.run(410);
    TEST_ASSERT_DOUBLE_WITHIN(1, 30, ossm::outMm());
}

void test_speed_zero_ends_the_move_on_its_way() {
    for (const int moveMs : {200, 500, 1000, 5000, 20000}) {
        char message[32];
        std::snprintf(message, sizeof(message), "a move of %d ms", moveMs);
        Mode mode;
        mode.send(0, moveMs);
        mode.run(moveMs * 2 / 5);
        const double from = ossm::outMm();
        mode.speed(0);
        mode.run(stopMs);
        // 100 mm in this time are at most twice as fast on the way.
        TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(from + 0.5 + 200.0 / moveMs * 40, ossm::outMm(), message);
        mode.expectItStands(message);
    }
}

void test_speed_zero_ends_a_move_back_too() {
    Mode mode;
    mode.send(0, 500);
    mode.run(600);
    mode.send(100, 5000);
    mode.run(2000);
    const double from = ossm::outMm();
    mode.speed(0);
    mode.run(stopMs);
    TEST_ASSERT_DOUBLE_WITHIN(2, from, ossm::outMm());
    mode.expectItStands("on its way back");
}

// From the speed the carriage has, whatever the last target asked for.
void test_speed_zero_brakes_from_the_speed_it_has() {
    for (const int later : {3, 20, 60}) {
        char message[24];
        std::snprintf(message, sizeof(message), "%d ms later", later);
        Mode mode;
        mode.send(100, 100);
        mode.run(5);
        mode.send(10, 300);
        mode.run(150);
        mode.send(0, 5000);
        mode.run(later);
        mode.speed(0);
        mode.run(stopMs);
        mode.expectItStands(message);
    }
}

void test_speed_zero_is_quick_at_any_sensation() {
    for (const double sensation : {0.0, 1.0, 10.0}) {
        char message[24];
        std::snprintf(message, sizeof(message), "sensation %.0f", sensation);
        Mode mode;
        mode.send(0, 10000);
        mode.run(5000);
        mode.sensation(sensation);
        mode.run(1);
        mode.speed(0);
        mode.run(200);
        mode.expectItStands(message);
    }
}

// A knob at its stop doesn't always read 0.
void test_a_speed_under_one_percent_is_zero() {
    Mode mode;
    mode.send(0, 5000);
    mode.run(2000);
    const double from = ossm::outMm();
    mode.speed(0.9);
    mode.run(stopMs);
    TEST_ASSERT_DOUBLE_WITHIN(2, from, ossm::outMm());
    mode.send(0, 3000);
    mode.expectItStands("0.9 %");
}

// The targets that come meanwhile are let pass. The next one starts where the
// carriage stands.
void test_it_goes_on_with_the_next_target() {
    Mode mode;
    mode.send(0, 5000);
    mode.run(2000);
    mode.speed(0);
    mode.send(100, 300);
    mode.send(20, 300);
    mode.run(stopMs);
    mode.expectItStands("speed 0");
    mode.speed(100);
    mode.expectItStands("without a new target");
    mode.send(100, 500);
    mode.run(510);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0, ossm::outMm());
}

// Sensation is the limit for the brake, too, but it never gets softer than the
// move's own.
void test_speed_zero_never_goes_past_the_target() {
    for (const double sensation : {1.0, 5.0, 20.0, 100.0}) {
        for (int at = 20; at < 620; at += 40) {
            char message[48];
            std::snprintf(message, sizeof(message), "sensation %.0f, after %d ms", sensation, at);
            Mode mode;
            mode.send(40, 600);
            mode.run(at);
            mode.sensation(sensation);
            mode.speed(0);
            mode.run(400);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(60 + oneStep, mode.most, message);
            mode.expectItStands(message);
        }
    }
}

// Whatever the app sends, and whenever Speed 0 comes.
void test_speed_zero_ends_any_stream() {
    std::mt19937 random(1);
    const auto pick = [&](int from, int to) { return from + static_cast<int>(random() % (to - from + 1)); };
    for (int run = 0; run < 150; ++run) {
        char message[24];
        std::snprintf(message, sizeof(message), "run %d", run);
        Mode mode;
        mode.sensation(pick(20, 100));
        for (int i = pick(1, 12); i > 0; --i) {
            mode.send(pick(0, 100), pick(20, 1500));
            if (pick(0, 1)) mode.run(pick(0, 700));
        }
        mode.speed(0);
        mode.run(stopMs + 100);
        mode.expectItStands(message);
        TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(-oneStep, mode.least, message);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(100 + oneStep, mode.most, message);
    }
}

// Where Depth ends it, 100 % being 100 mm. The move keeps its own brake as long
// as that is enough.
void test_smaller_depth_ends_the_move_there() {
    for (const int moveMs : {300, 1000, 5000, 20000}) {
        for (const int depth : {80, 60, 45}) {
            if (moveMs < 1000 && depth < 60) continue;  // Too late for that.
            char message[48];
            std::snprintf(message, sizeof(message), "a move of %d ms, depth %d", moveMs, depth);
            Mode mode;
            mode.send(0, moveMs);
            while (ossm::outMm() < 30) mode.run(1);
            mode.depth(depth);
            mode.run(moveMs);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, depth, ossm::outMm(), message);
            TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(depth + oneStep, mode.most, message);
            mode.expectItStands(message);
        }
    }
}

// Too late for the new depth, or past it already.
void test_too_late_for_the_depth_it_ends_as_at_speed_zero() {
    for (const int moveMs : {200, 500, 1000, 5000, 20000}) {
        for (const double ahead : {-20.0, 0.0, 0.05}) {
            char message[48];
            std::snprintf(message, sizeof(message), "a move of %d ms, %.2f mm ahead", moveMs, ahead);
            double stands[2];
            for (const bool speedZero : {false, true}) {
                Mode mode;
                mode.send(0, moveMs);
                mode.run(moveMs * 2 / 5);
                if (speedZero)
                    mode.speed(0);
                else
                    mode.depth(ossm::outMm() + ahead);
                mode.run(stopMs);
                mode.expectItStands(message);
                stands[speedZero] = ossm::outMm();
            }
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, stands[1], stands[0], message);
        }
    }
}

// A move that ends within the new depth, and one on its way back, go on as if
// nothing had happened.
void test_smaller_depth_leaves_other_moves_alone() {
    for (const bool back : {false, true}) {
        std::vector<double> way[2];
        for (const bool smaller : {false, true}) {
            Mode mode;
            if (back) {
                mode.send(0, 500);
                mode.run(600);
            }
            mode.send(back ? 100 : 50, 1000);
            mode.run(400);
            if (smaller) mode.depth(back ? 30 : 60);
            for (int ms = 0; ms < 800; ++ms) {
                mode.run(1);
                way[smaller].push_back(ossm::outMm());
            }
            TEST_ASSERT_DOUBLE_WITHIN(1, back ? 0 : 50, ossm::outMm());
        }
        TEST_ASSERT_TRUE(way[0] == way[1]);
    }
}

void test_larger_depth_counts_from_the_next_target() {
    Mode mode;
    mode.depth(50);
    mode.run(5);
    mode.send(0, 1000);
    mode.run(400);
    mode.depth(100);
    mode.run(800);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 50, ossm::outMm());
    mode.send(0, 1000);
    mode.run(1200);
    TEST_ASSERT_DOUBLE_WITHIN(oneStep, 100, ossm::outMm());
}

// A knob that is turned down goes there one percent at a time.
void test_depth_that_goes_down_bit_by_bit() {
    for (const int moveMs : {1000, 3000, 10000}) {
        char message[32];
        std::snprintf(message, sizeof(message), "a move of %d ms", moveMs);
        Mode mode;
        mode.send(0, moveMs);
        while (ossm::outMm() < 30) mode.run(1);
        for (int depth = 99; depth >= 60; --depth) {
            const double from = ossm::outMm();
            mode.depth(depth);
            mode.run(moveMs / 400);
            TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(from, ossm::outMm(), message);
        }
        mode.run(moveMs * 2);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, 60, ossm::outMm(), message);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(60 + oneStep, mode.most, message);
    }
}

void test_the_stream_goes_on_within_the_smaller_depth() {
    Mode mode;
    mode.send(0, 1000);
    mode.run(400);
    mode.depth(60);
    mode.run(600);
    mode.send(100, 500);
    mode.run(510);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0, ossm::outMm());
    mode.send(0, 500);
    mode.run(510);
    TEST_ASSERT_DOUBLE_WITHIN(1, 60, ossm::outMm());
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(60 + oneStep, mode.most);
}

// A larger Stroke can bring a nearer target, too late for the brake. The
// carriage goes past it and comes back, but not past the smaller Depth.
void test_smaller_depth_counts_on_the_way_past_a_nearer_target() {
    for (const int later : {3, 15, 30}) {
        char message[24];
        std::snprintf(message, sizeof(message), "%d ms later", later);
        double most[2], stands[2];
        for (const bool speedZero : {false, true}) {
            Mode mode;
            mode.send(100, 100);
            mode.run(5);
            mode.stroke(20);
            mode.send(50, 300);
            mode.run(150);
            mode.stroke(100);
            mode.send(40, 300);
            mode.run(later);
            if (speedZero)
                mode.speed(0);
            else
                mode.depth(70);
            mode.run(1000);
            most[speedZero] = mode.most;
            stands[speedZero] = ossm::outMm();
        }
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(std::max(70.0, most[1]) + oneStep, most[0], message);
        TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(oneStep, most[1] > 70 ? stands[1] : 60, stands[0], message);
    }
}

// A move that Speed 0 has ended stays ended, whatever Depth does meanwhile.
void test_smaller_depth_after_speed_zero_changes_nothing() {
    for (int later = 0; later <= 40; later += 4) {
        char message[24];
        std::snprintf(message, sizeof(message), "%d ms later", later);
        Mode mode;
        mode.send(0, 500);
        mode.run(200);
        mode.speed(0);
        mode.run(later);
        mode.depth(80);
        mode.run(stopMs);
        TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(65, ossm::outMm(), message);
        mode.expectItStands(message);
    }
}

// Near the over-voltage alarm the drive guard softens every brake: one that
// would just end at the depth is too soft then, and the hardest one ends it.
void test_smaller_depth_takes_the_drive_guards_share() {
    double stands[2];
    for (const bool speedZero : {false, true}) {
        Mode mode;
        ossm::protect(0.4f);
        mode.send(0, 2000);
        while (ossm::outMm() < 30) mode.run(1);
        if (speedZero)
            mode.speed(0);
        else
            mode.depth(ossm::outMm() + 1.5);
        mode.run(1000);
        stands[speedZero] = ossm::outMm();
    }
    TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(stands[1] + oneStep, stands[0]);
}

// Whatever the app sends, and whenever Depth gets smaller: no further than the
// new depth, or than Speed 0 at the same moment would have let it.
void test_smaller_depth_counts_for_any_stream() {
    for (int run = 0; run < 150; ++run) {
        char message[24];
        std::snprintf(message, sizeof(message), "run %d", run);
        double most[2], depth = 0;
        for (const bool speedZero : {false, true}) {
            std::mt19937 random(run);
            const auto pick = [&](int from, int to) { return from + static_cast<int>(random() % (to - from + 1)); };
            Mode mode;
            if (pick(0, 3) == 0) ossm::protect(pick(20, 100) / 100.0f);
            mode.sensation(pick(20, 100));
            mode.stroke(pick(20, 100));
            for (int i = pick(1, 12); i > 0; --i) {
                mode.send(pick(0, 100), pick(20, 1500));
                if (pick(0, 1)) mode.run(pick(0, 700));
                if (pick(0, 3) == 0) mode.stroke(pick(20, 100));
            }
            depth = pick(5, 95);
            if (speedZero)
                mode.speed(0);
            else
                mode.depth(depth);
            mode.most = ossm::outMm();
            mode.run(2000);
            most[speedZero] = mode.most;
            TEST_ASSERT_GREATER_OR_EQUAL_DOUBLE_MESSAGE(-oneStep, mode.least, message);
        }
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE_MESSAGE(std::max(depth, most[1]) + oneStep, most[0], message);
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_moves_end_where_and_when_the_app_says);
    RUN_TEST(test_speed_zero_ends_the_move_on_its_way);
    RUN_TEST(test_speed_zero_ends_a_move_back_too);
    RUN_TEST(test_speed_zero_brakes_from_the_speed_it_has);
    RUN_TEST(test_speed_zero_is_quick_at_any_sensation);
    RUN_TEST(test_a_speed_under_one_percent_is_zero);
    RUN_TEST(test_it_goes_on_with_the_next_target);
    RUN_TEST(test_speed_zero_never_goes_past_the_target);
    RUN_TEST(test_speed_zero_ends_any_stream);
    RUN_TEST(test_smaller_depth_ends_the_move_there);
    RUN_TEST(test_too_late_for_the_depth_it_ends_as_at_speed_zero);
    RUN_TEST(test_smaller_depth_leaves_other_moves_alone);
    RUN_TEST(test_larger_depth_counts_from_the_next_target);
    RUN_TEST(test_depth_that_goes_down_bit_by_bit);
    RUN_TEST(test_the_stream_goes_on_within_the_smaller_depth);
    RUN_TEST(test_smaller_depth_counts_on_the_way_past_a_nearer_target);
    RUN_TEST(test_smaller_depth_after_speed_zero_changes_nothing);
    RUN_TEST(test_smaller_depth_takes_the_drive_guards_share);
    RUN_TEST(test_smaller_depth_counts_for_any_stream);
    return UNITY_END();
}
