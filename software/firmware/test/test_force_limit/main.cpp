#include <unity.h>

#include <cmath>
#include <cstdint>

#include "MenuItems.h"
#include "force_limit_logic.h"

void setUp() {}
void tearDown() {}

using namespace force_limit;

void test_setting_is_clamped_and_100_is_off() {
    TEST_ASSERT_EQUAL(0, clampPercent(-5));
    TEST_ASSERT_EQUAL(30, clampPercent(30.4f));
    TEST_ASSERT_EQUAL(100, clampPercent(250));
    TEST_ASSERT_EQUAL(100, clampPercent(NAN));
    TEST_ASSERT_TRUE(enabled(0));
    TEST_ASSERT_TRUE(enabled(99));
    TEST_ASSERT_FALSE(enabled(100));
}

void test_ceiling_scales_between_the_two_currents() {
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.03f, ceilingAmps(0, 0.03f, 2.8f));
    // Squared: half the setting is a quarter of the way up the range.
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.2793f, ceilingAmps(30, 0.03f, 2.8f));
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 0.7225f, ceilingAmps(50, 0.03f, 2.8f));
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 2.7449f, ceilingAmps(99, 0.03f, 2.8f));
    for (int percent = 1; percent < 100; ++percent)
        TEST_ASSERT_TRUE(ceilingAmps(percent, 0.03f, 2.8f) > ceilingAmps(percent - 1, 0.03f, 2.8f));
    // Off, or a range that makes no sense: no ceiling at all.
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(100, 0.5f, 4.0f)));
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(50, 4.0f, 0.5f)));
    TEST_ASSERT_TRUE(std::isnan(ceilingAmps(50, 0.0f, 4.0f)));
}

void test_brief_spike_does_not_yield() {
    Limiter limiter;
    TEST_ASSERT_FALSE(limiter.sample(1, 0, 2.0f, 1.0f));
    TEST_ASSERT_FALSE(limiter.sample(2, 5, 2.0f, 1.0f));
    TEST_ASSERT_FALSE(limiter.sample(3, 10, 0.5f, 1.0f));  // back under
    TEST_ASSERT_FALSE(limiter.sample(4, 15, 2.0f, 1.0f));
    TEST_ASSERT_FALSE(limiter.sample(5, 20, 2.0f, 1.0f));
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
}

void test_three_readings_over_the_ceiling_yield_and_ease_off() {
    Limiter limiter;
    TEST_ASSERT_FALSE(limiter.sample(1, 0, 1.2f, 1.0f));
    TEST_ASSERT_FALSE(limiter.sample(2, 5, 1.2f, 1.0f));
    TEST_ASSERT_TRUE(limiter.sample(3, 10, 1.2f, 1.0f));
    TEST_ASSERT_EQUAL_UINT32(1, limiter.trips());
    // Just over the ceiling eases a little: at most a tenth, plus the step.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.88f, limiter.speedScale());
}

void test_a_reading_just_over_the_ceiling_trims_speed_and_lets_the_stroke_finish() {
    Limiter limiter;
    bool yielded = false;
    for (uint32_t i = 1; i <= 3; ++i) yielded |= limiter.sample(i, i * 5, 1.1f, 1.0f);
    TEST_ASSERT_FALSE(yielded);
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
    TEST_ASSERT_EQUAL_UINT32(1, limiter.trims());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.95f, limiter.speedScale());
    // It keeps trimming while the reading stays there, one step per 0.4 s.
    uint32_t sequence = 3;
    for (uint32_t now = 20; now < 1300; now += 5) yielded |= limiter.sample(++sequence, now, 1.1f, 1.0f);
    TEST_ASSERT_FALSE(yielded);
    TEST_ASSERT_EQUAL_UINT32(4, limiter.trims());
    // Past the margin the stroke ends.
    Limiter over;
    for (uint32_t i = 1; i <= 3; ++i) yielded = over.sample(i, i * 5, 1.16f, 1.0f);
    TEST_ASSERT_TRUE(yielded);
}

void test_a_reading_far_over_the_ceiling_eases_more_but_not_without_limit() {
    Limiter twice;
    for (uint32_t i = 1; i <= 3; ++i) twice.sample(i, i * 5, 2.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.6871f, twice.speedScale());  // sqrt(1/2) - 0.02
    Limiter tenfold;
    for (uint32_t i = 1; i <= 3; ++i) tenfold.sample(i, i * 5, 10.0f, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.58f, tenfold.speedScale());
}

void test_the_same_reading_is_counted_once() {
    Limiter limiter;
    for (int i = 0; i < 10; ++i) TEST_ASSERT_FALSE(limiter.sample(7, i, 3.0f, 1.0f));
    TEST_ASSERT_EQUAL_UINT32(0, limiter.trips());
}

void test_braking_current_does_not_yield_again_at_once() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    bool yielded = false;
    for (int i = 0; i < 3; ++i, now += 5) yielded = limiter.sample(++sequence, now, 2.0f, 1.0f);
    TEST_ASSERT_TRUE(yielded);
    const float once = limiter.speedScale();
    // Still over while the reading catches up with the brake: held off 400 ms.
    for (; now < 400; now += 5) TEST_ASSERT_FALSE(limiter.sample(++sequence, now, 2.0f, 1.0f));
    TEST_ASSERT_EQUAL_UINT32(1, limiter.trips());
    // Still over after that: yield again, slower still.
    bool again = false;
    for (int i = 0; i < 8 && !again; ++i, now += 5) again = limiter.sample(++sequence, now, 2.0f, 1.0f);
    TEST_ASSERT_TRUE(again);
    TEST_ASSERT_EQUAL_UINT32(2, limiter.trips());
    TEST_ASSERT_TRUE(limiter.speedScale() < once);
}

void test_a_ceiling_that_is_never_met_stops_the_machine() {
    Limiter limiter;
    uint32_t sequence = 0;
    for (uint32_t now = 0; now < 8000; now += 5) limiter.sample(++sequence, now, 2.0f, 1.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limiter.speedScale());
}

static void quiet(Limiter &limiter, uint32_t &sequence, uint32_t &now, uint32_t until, float ceiling = 1.0f) {
    for (; now < until; now += 5) {
        limiter.sample(++sequence, now, 0.3f * ceiling, ceiling);
        limiter.tick(now, ceiling);
    }
}

void test_speed_recovers_after_clean_strokes() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    for (int i = 0; i < 3; ++i, now += 5) limiter.sample(++sequence, now, 2.0f, 1.0f);
    const float eased = limiter.speedScale();
    // Nothing recovers for the first two seconds.
    quiet(limiter, sequence, now, 1900);
    TEST_ASSERT_EQUAL_FLOAT(eased, limiter.speedScale());
    // Quick up to nine tenths of the speed that passed the ceiling (1.0)...
    quiet(limiter, sequence, now, 4300);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.90f, limiter.speedScale());
    // ...a creep to 97 % of it...
    quiet(limiter, sequence, now, 11500);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.97f, limiter.speedScale());
    // ...and a crawl above that, so the pattern does not run straight back.
    quiet(limiter, sequence, now, 15500);
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.98f, limiter.speedScale());
    quiet(limiter, sequence, now, 30000);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
}

void test_raising_the_ceiling_recovers_at_the_quick_rate() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    for (int i = 0; i < 3; ++i, now += 5) limiter.sample(++sequence, now, 2.0f, 1.0f);
    quiet(limiter, sequence, now, 5000);
    TEST_ASSERT_TRUE(limiter.speedScale() < 0.93f);
    // The user raises the limit: the remembered speed no longer applies.
    quiet(limiter, sequence, now, 6500, 1.5f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
}

void test_no_readings_with_a_ceiling_set_stops_the_machine() {
    Limiter limiter;
    limiter.tick(0, 1.0f);
    TEST_ASSERT_TRUE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limiter.speedScale());
    limiter.sample(1, 10, 0.2f, 1.0f);
    limiter.tick(10, 1.0f);
    TEST_ASSERT_FALSE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
    // The HAT goes quiet.
    limiter.tick(200, 1.0f);
    TEST_ASSERT_FALSE(limiter.stale());
    limiter.tick(300, 1.0f);
    TEST_ASSERT_TRUE(limiter.stale());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, limiter.speedScale());
}

void test_switching_the_ceiling_off_restores_full_speed() {
    Limiter limiter;
    uint32_t sequence = 0, now = 0;
    for (int i = 0; i < 3; ++i, now += 5) limiter.sample(++sequence, now, 2.0f, 1.0f);
    TEST_ASSERT_TRUE(limiter.speedScale() < 1.0f);
    limiter.tick(now, NAN);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, limiter.speedScale());
    // And with no ceiling nothing yields, whatever the motor draws.
    for (int i = 0; i < 20; ++i, now += 5) TEST_ASSERT_FALSE(limiter.sample(++sequence, now, 9.0f, NAN));
    limiter.tick(now + 5000, NAN);
    TEST_ASSERT_FALSE(limiter.stale());
}

void test_brake_stops_within_the_time_but_never_gentler_than_the_stroke() {
    // 100 mm/s at 20 steps/mm, stopped in 40 ms: 2 mm of travel.
    TEST_ASSERT_EQUAL_UINT32(50000, brakeAcceleration(2000, 1000, 40, 1000000));
    // 660 mm/s: 16.5 m/s2, about what the pattern's own turn-around uses.
    TEST_ASSERT_EQUAL_UINT32(330000, brakeAcceleration(13200, 1000, 40, 1000000));
    // The stroke's own ramp already stops sooner.
    TEST_ASSERT_EQUAL_UINT32(90000, brakeAcceleration(2000, 90000, 40, 1000000));
    // Never above the machine's limit.
    TEST_ASSERT_EQUAL_UINT32(1000000, brakeAcceleration(60000, 1000, 40, 1000000));
    TEST_ASSERT_EQUAL_UINT32(1, brakeAcceleration(0, 0, 0, 1000000));
}

void test_a_yield_nobody_took_in_time_is_dropped() {
    TEST_ASSERT_TRUE(yieldCurrent(1000, 1000));
    TEST_ASSERT_TRUE(yieldCurrent(1000, 1100));
    TEST_ASSERT_FALSE(yieldCurrent(1000, 1101));
    // millis() wrapping between the yield and the mode taking it.
    TEST_ASSERT_TRUE(yieldCurrent(0xFFFFFFF0u, 0x00000010u));
    TEST_ASSERT_FALSE(yieldCurrent(0xFFFFFFF0u, 0x00000100u));
}

struct FakeAxis {
    bool running = true;
    uint32_t acceleration = 4000;
    uint32_t speedMilliHz = 2000000;
    int applied = 0, stops = 0;
    uint32_t stopAcceleration = 0;
    bool isRunning() { return running; }
    uint32_t getAcceleration() { return acceleration; }
    int8_t setAcceleration(int32_t value) { acceleration = value; return 0; }
    uint32_t getSpeedInMilliHz() { return speedMilliHz; }
    void applySpeedAcceleration() { ++applied; }
    void stopMoveForOwner(uint64_t, bool (*)(uint64_t)) { ++stops; stopAcceleration = acceleration; }
};

void test_end_stroke_brakes_then_restores_the_ramp() {
    FakeAxis axis;
    int waits = 0;
    endStroke(axis, 1000000, 1, nullptr, [&] {
        if (++waits == 3) axis.running = false;
        return true;
    });
    TEST_ASSERT_EQUAL(1, axis.stops);
    TEST_ASSERT_EQUAL(1, axis.applied);
    TEST_ASSERT_EQUAL_UINT32(50000, axis.stopAcceleration);
    TEST_ASSERT_EQUAL_UINT32(4000, axis.acceleration);
    TEST_ASSERT_EQUAL(3, waits);
}

void test_end_stroke_leaves_a_stopped_axis_alone_and_gives_up_when_told() {
    FakeAxis stopped;
    stopped.running = false;
    endStroke(stopped, 1000000, 1, nullptr, [] { return true; });
    TEST_ASSERT_EQUAL(0, stopped.stops);

    FakeAxis stuck;
    int waits = 0;
    endStroke(stuck, 1000000, 1, nullptr, [&] { return ++waits < 5; });
    TEST_ASSERT_EQUAL(5, waits);
    TEST_ASSERT_EQUAL_UINT32(4000, stuck.acceleration);
}

void test_force_joins_the_stroke_engine_click_cycle_only_when_offered() {
    // Stroke 0, Depth 1, Sensation 2, Buffer 3 (Streaming only), Force 4.
    TEST_ASSERT_EQUAL(1, nextStrokeEngineControl(0, false));
    TEST_ASSERT_EQUAL(2, nextStrokeEngineControl(1, false));
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(2, false));
    TEST_ASSERT_EQUAL(4, nextStrokeEngineControl(2, true));
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(4, true));
    // The ceiling was switched off while the knob was on Force.
    TEST_ASSERT_EQUAL(0, nextStrokeEngineControl(4, false));
}

void test_warm_up_mode_is_listed_only_with_a_hat() {
    Menu rows[Menu::NUM_OPTIONS];
    const int without = visibleMenuOptions(false, rows);
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS - 1, without);
    for (int row = 0; row < without; ++row) {
        TEST_ASSERT_TRUE(rows[row] != Menu::WarmUp);
        // Without a HAT the menu is exactly what it was before.
        TEST_ASSERT_EQUAL(row, rows[row]);
    }
    const int with = visibleMenuOptions(true, rows);
    TEST_ASSERT_EQUAL(Menu::NUM_OPTIONS, with);
    TEST_ASSERT_EQUAL(Menu::SimplePenetration, rows[0]);
    TEST_ASSERT_EQUAL(Menu::StrokeEngine, rows[1]);
    TEST_ASSERT_EQUAL(Menu::WarmUp, rows[2]);
    TEST_ASSERT_EQUAL(Menu::Streaming, rows[3]);
    TEST_ASSERT_EQUAL_STRING("Warm Up Mode", menuStrings[Menu::WarmUp]);
    TEST_ASSERT_EQUAL(2, menuRowOf(Menu::WarmUp, rows, with));
    // Selected, then the HAT stopped answering: fall back to the first row.
    const int gone = visibleMenuOptions(false, rows);
    TEST_ASSERT_EQUAL(0, menuRowOf(Menu::WarmUp, rows, gone));
}

void test_existing_menu_values_did_not_move() {
    // These values are also sent over BLE.
    TEST_ASSERT_EQUAL(0, Menu::SimplePenetration);
    TEST_ASSERT_EQUAL(1, Menu::StrokeEngine);
    TEST_ASSERT_EQUAL(2, Menu::Streaming);
    TEST_ASSERT_EQUAL(8, Menu::SavedPatterns);
    TEST_ASSERT_EQUAL(9, Menu::WarmUp);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_setting_is_clamped_and_100_is_off);
    RUN_TEST(test_ceiling_scales_between_the_two_currents);
    RUN_TEST(test_brief_spike_does_not_yield);
    RUN_TEST(test_three_readings_over_the_ceiling_yield_and_ease_off);
    RUN_TEST(test_a_reading_just_over_the_ceiling_trims_speed_and_lets_the_stroke_finish);
    RUN_TEST(test_a_reading_far_over_the_ceiling_eases_more_but_not_without_limit);
    RUN_TEST(test_the_same_reading_is_counted_once);
    RUN_TEST(test_braking_current_does_not_yield_again_at_once);
    RUN_TEST(test_a_ceiling_that_is_never_met_stops_the_machine);
    RUN_TEST(test_speed_recovers_after_clean_strokes);
    RUN_TEST(test_raising_the_ceiling_recovers_at_the_quick_rate);
    RUN_TEST(test_no_readings_with_a_ceiling_set_stops_the_machine);
    RUN_TEST(test_switching_the_ceiling_off_restores_full_speed);
    RUN_TEST(test_brake_stops_within_the_time_but_never_gentler_than_the_stroke);
    RUN_TEST(test_a_yield_nobody_took_in_time_is_dropped);
    RUN_TEST(test_end_stroke_brakes_then_restores_the_ramp);
    RUN_TEST(test_end_stroke_leaves_a_stopped_axis_alone_and_gives_up_when_told);
    RUN_TEST(test_force_joins_the_stroke_engine_click_cycle_only_when_offered);
    RUN_TEST(test_warm_up_mode_is_listed_only_with_a_hat);
    RUN_TEST(test_existing_menu_values_did_not_move);
    return UNITY_END();
}
