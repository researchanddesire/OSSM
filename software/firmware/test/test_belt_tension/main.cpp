#include <unity.h>

#include <cmath>
#include <cstring>

#include "belt_tension_logic.h"

using namespace belt_tension;

void setUp(void) {}
void tearDown(void) {}

void test_cap_register_is_whole_percent_with_no_stall_alarm() {
    TEST_ASSERT_EQUAL_UINT16(340, capRegister(34));
    TEST_ASSERT_EQUAL_UINT16(0, capRegister(34) % 10);
    // Never below the drive's working minimum or above its register range.
    TEST_ASSERT_EQUAL_UINT16(50, capRegister(1));
    TEST_ASSERT_EQUAL_UINT16(600, capRegister(90));
    // The servo's own cap's units digit is its stall time, not output.
    TEST_ASSERT_EQUAL(56, ownPercent(563));
}

void test_force_is_a_share_of_the_servos_own_cap() {
    TEST_ASSERT_EQUAL(28, forceCapPercent(50, 56));
    TEST_ASSERT_EQUAL(42, forceCapPercent(75, 56));
    TEST_ASSERT_EQUAL(56, forceCapPercent(100, 56));
    TEST_ASSERT_EQUAL(56, forceCapPercent(120, 56));
    TEST_ASSERT_EQUAL(11, forceCapPercent(20, 56));
    // Never below the register floor.
    TEST_ASSERT_EQUAL(Tuning().minLevelCapPercent, forceCapPercent(5, 56));
}

void test_levels_start_at_50_or_resume_at_the_slip() {
    TEST_ASSERT_EQUAL(50, firstLevel(0));
    TEST_ASSERT_EQUAL(65, firstLevel(65));
    TEST_ASSERT_EQUAL(100, firstLevel(120));
}

void test_levels_climb_in_5s_to_100_then_stop() {
    TEST_ASSERT_EQUAL(55, nextLevel(50));
    TEST_ASSERT_EQUAL(70, nextLevel(65));
    TEST_ASSERT_EQUAL(100, nextLevel(99));
    TEST_ASSERT_EQUAL(0, nextLevel(100));
    int level = firstLevel(0), count = 0;
    while (level != 0 && count < 100) {
        level = nextLevel(level);
        ++count;
    }
    TEST_ASSERT_EQUAL(11, count);  // 50, 55, ... 100
}

void test_belt_stretch_is_not_a_slip() {
    // Depth creeping up a few tenths per level.
    TEST_ASSERT_TRUE(judge(0.35f, 0.20f, 0.05f) == Slip::None);
    TEST_ASSERT_TRUE(judge(0.20f, NAN, -0.10f) == Slip::None);
    // Not measured: no verdict from the missing value.
    TEST_ASSERT_TRUE(judge(0.50f, 0.40f, NAN) == Slip::None);
}

void test_a_skipped_tooth_moves_the_stop() {
    // One 2 mm tooth: the stop, touched lightly again, is ~2 mm further on.
    TEST_ASSERT_TRUE(judge(0.6f, 0.5f, 2.0f) == Slip::Shift);
    TEST_ASSERT_TRUE(judge(0.6f, NAN, 1.0f) == Slip::Shift);
    // Either way round.
    TEST_ASSERT_TRUE(judge(0.6f, 0.5f, -1.9f) == Slip::Shift);
}

void test_a_jump_in_depth_is_a_slip_even_if_the_belt_settled_back() {
    TEST_ASSERT_TRUE(judge(2.1f, 0.6f, 0.2f) == Slip::Jump);
}

void test_runaway_wins() {
    TEST_ASSERT_TRUE(judge(6.5f, 0.6f, 0.0f) == Slip::Runaway);
}

void test_tension_is_the_highest_level_held() {
    TEST_ASSERT_EQUAL(65, heldBelow(70, 50));
    // Slipped at the run's first level: held none of them (below 50 %).
    TEST_ASSERT_EQUAL(0, heldBelow(50, 50));
    // A resumed run that slips at once is below where it resumed.
    TEST_ASSERT_EQUAL(0, heldBelow(70, 70));
    TEST_ASSERT_EQUAL(70, heldBelow(75, 70));
}

void test_tighten_a_quarter_turn_per_10_percent_up_to_three_quarters() {
    TEST_ASSERT_EQUAL(0, tightenQuarters(100));
    TEST_ASSERT_EQUAL(1, tightenQuarters(95));
    TEST_ASSERT_EQUAL(1, tightenQuarters(90));
    TEST_ASSERT_EQUAL(2, tightenQuarters(80));
    TEST_ASSERT_EQUAL(3, tightenQuarters(70));
    TEST_ASSERT_EQUAL(3, tightenQuarters(45));
}

void test_advice_starts_with_a_quarter_turn() {
    TurnAdvisor advisor;
    advisor.record(0, 50);
    TEST_ASSERT_EQUAL_FLOAT(0.25f, advisor.recommend(50, 100, NAN));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, advisor.recommend(100, 100, NAN));
}

void test_advice_uses_a_stored_slope_before_the_session_has_one() {
    TurnAdvisor advisor;
    advisor.record(0, 60);
    // 80 points per turn: 40 points to go is half a turn.
    TEST_ASSERT_EQUAL_FLOAT(0.5f, advisor.recommend(60, 100, 80.0f));
}

void test_advice_learns_from_the_last_two_screw_positions() {
    TurnAdvisor advisor;
    advisor.record(0, 50);
    advisor.record(0.25f, 70);  // 80 points per turn
    TEST_ASSERT_EQUAL_FLOAT(80.0f, advisor.sessionSlope());
    TEST_ASSERT_EQUAL_FLOAT(0.375f, advisor.recommend(70, 100, NAN));
    // Steeper near the top (non-linear): the newest pair steers.
    advisor.record(0.25f, 95);  // 100 points per turn
    TEST_ASSERT_EQUAL_FLOAT(100.0f, advisor.sessionSlope());
    TEST_ASSERT_EQUAL_FLOAT(0.125f, advisor.recommend(95, 100, 40.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.5f, advisor.totalTurns());
}

void test_advice_ignores_untouched_or_loosened_screws() {
    TurnAdvisor advisor;
    advisor.record(0, 50);
    advisor.record(0, 52);  // retried without turning
    TEST_ASSERT_TRUE(std::isnan(advisor.sessionSlope()));
    advisor.record(-0.25f, 60);  // tension rose while loosening: noise
    TEST_ASSERT_TRUE(std::isnan(advisor.sessionSlope()));
    TEST_ASSERT_EQUAL_FLOAT(0.25f, advisor.recommend(60, 100, NAN));
}

void test_advice_is_kept_within_limits() {
    TurnAdvisor advisor;
    advisor.record(0, 10);
    advisor.record(0.125f, 12);  // 16 points per turn: 88 to go
    TEST_ASSERT_EQUAL_FLOAT(TurnAdvisor::maxTurns, advisor.recommend(12, 100, NAN));
}

void test_slopes_blend() {
    TEST_ASSERT_EQUAL_FLOAT(60.0f, blendSlope(NAN, 60.0f));
    TEST_ASSERT_EQUAL_FLOAT(70.0f, blendSlope(60.0f, 80.0f));
    TEST_ASSERT_EQUAL_FLOAT(60.0f, blendSlope(60.0f, NAN));
}

void test_turns_format_in_eighths() {
    char text[16];
    formatTurns(0, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("+0", text);
    formatTurns(2, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("+1/4", text);
    formatTurns(3, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("+3/8", text);
    formatTurns(-10, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("-1 1/4", text);
    formatTurns(16, text, sizeof(text));
    TEST_ASSERT_EQUAL_STRING("+2", text);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_cap_register_is_whole_percent_with_no_stall_alarm);
    RUN_TEST(test_force_is_a_share_of_the_servos_own_cap);
    RUN_TEST(test_levels_start_at_50_or_resume_at_the_slip);
    RUN_TEST(test_levels_climb_in_5s_to_100_then_stop);
    RUN_TEST(test_tighten_a_quarter_turn_per_10_percent_up_to_three_quarters);
    RUN_TEST(test_belt_stretch_is_not_a_slip);
    RUN_TEST(test_a_skipped_tooth_moves_the_stop);
    RUN_TEST(test_a_jump_in_depth_is_a_slip_even_if_the_belt_settled_back);
    RUN_TEST(test_runaway_wins);
    RUN_TEST(test_tension_is_the_highest_level_held);
    RUN_TEST(test_advice_starts_with_a_quarter_turn);
    RUN_TEST(test_advice_uses_a_stored_slope_before_the_session_has_one);
    RUN_TEST(test_advice_learns_from_the_last_two_screw_positions);
    RUN_TEST(test_advice_ignores_untouched_or_loosened_screws);
    RUN_TEST(test_advice_is_kept_within_limits);
    RUN_TEST(test_slopes_blend);
    RUN_TEST(test_turns_format_in_eighths);
    return UNITY_END();
}
