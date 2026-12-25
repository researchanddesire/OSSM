#include "mode.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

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
    return UNITY_END();
}
