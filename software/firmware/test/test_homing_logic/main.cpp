#include <unity.h>
#include "homing_logic.h"

void setUp(void) {}
void tearDown(void) {}

// ─── isCurrentOverLimit ───

void test_isCurrentOverLimit_above_threshold(void) {
    // reading=5.0, offset=1.0, threshold=3.0 → (5-1)=4 > 3 → true
    TEST_ASSERT_TRUE(homing_logic::isCurrentOverLimit(5.0f, 1.0f, 3.0f));
}

void test_isCurrentOverLimit_below_threshold(void) {
    // reading=3.0, offset=1.0, threshold=3.0 → (3-1)=2 > 3 → false
    TEST_ASSERT_FALSE(homing_logic::isCurrentOverLimit(3.0f, 1.0f, 3.0f));
}

void test_isCurrentOverLimit_exactly_at_threshold(void) {
    // reading=4.5, offset=1.0, threshold=3.5 → (4.5-1)=3.5 > 3.5 → false (not strictly greater)
    TEST_ASSERT_FALSE(homing_logic::isCurrentOverLimit(4.5f, 1.0f, 3.5f));
}

// ─── calculateMeasuredStroke ───

void test_calculateMeasuredStroke_positive_position(void) {
    // position=5000, max=10000 → 5000
    float result = homing_logic::calculateMeasuredStroke(5000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, result);
}

void test_calculateMeasuredStroke_negative_position(void) {
    // position=-5000, max=10000 → abs → 5000
    float result = homing_logic::calculateMeasuredStroke(-5000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(5000.0f, result);
}

void test_calculateMeasuredStroke_clamped_to_max(void) {
    // position=15000, max=10000 → clamped to 10000
    float result = homing_logic::calculateMeasuredStroke(15000, 10000.0f);
    TEST_ASSERT_EQUAL_FLOAT(10000.0f, result);
}

// ─── calculatePostHomingPosition ───

void test_final_home_park_uses_millimetres_from_retracted_reference(void) {
    TEST_ASSERT_EQUAL_INT32(-100, homing_logic::calculatePostHomingPosition(1, 5000, 12.5f, 8));
    TEST_ASSERT_EQUAL_INT32(-50, homing_logic::calculatePostHomingPosition(1, 5000, 0.5f, 100));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, 0.0f, 100));
}

void test_final_home_park_stays_in_calibrated_travel(void) {
    TEST_ASSERT_EQUAL_INT32(-800, homing_logic::calculatePostHomingPosition(1, 800, 100, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, -1, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, NAN, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, NAN, 50, 40));
    TEST_ASSERT_EQUAL_INT32(0, homing_logic::calculatePostHomingPosition(1, 5000, 50, 0));
}

void test_first_pass_uses_measured_return_independent_of_park_setting(void) {
    TEST_ASSERT_EQUAL_INT32(5000, homing_logic::calculatePostHomingPosition(-1, 5000, 12.5f, 8));
}

// ─── isHomingTimedOut ───

void test_isHomingTimedOut_not_timed_out(void) {
    // 30000ms, timeout=40000 → false
    TEST_ASSERT_FALSE(homing_logic::isHomingTimedOut(30000, 40000));
}

void test_isHomingTimedOut_timed_out(void) {
    // 41000ms, timeout=40000 → true
    TEST_ASSERT_TRUE(homing_logic::isHomingTimedOut(41000, 40000));
}

// ─── isStrokeTooShortLogic ───

void test_isStrokeTooShort_above_min(void) {
    // measured=100, min=50 → false (100 > 50)
    TEST_ASSERT_FALSE(homing_logic::isStrokeTooShortLogic(100.0f, 50.0f));
}

void test_isStrokeTooShort_below_min(void) {
    // measured=30, min=50 → true (30 <= 50)
    TEST_ASSERT_TRUE(homing_logic::isStrokeTooShortLogic(30.0f, 50.0f));
}

void test_isStrokeTooShort_equal_to_min(void) {
    // measured=50, min=50 → true (50 <= 50, equal)
    TEST_ASSERT_TRUE(homing_logic::isStrokeTooShortLogic(50.0f, 50.0f));
}

void test_sensorless_seek_requires_contact_before_travel_ends(void) {
    using namespace homing_logic;
    // Current rise and default threshold from the reported missed end stop.
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, true, 4.07f, 6) == SeekResult::Seeking);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, false, 4.07f, 6) == SeekResult::TravelEnded);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, false, 7, 6) == SeekResult::TravelEnded);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(false, true, 7, 6) == SeekResult::Contact);
    TEST_ASSERT_TRUE(evaluateSensorlessSeek(true, true, 7, 6) == SeekResult::TimedOut);
}

// ─── RestUnload: a servo left pressing on a stop ───

namespace {
using homing_logic::RestUnload;
using Action = homing_logic::RestUnload::Action;
constexpr float contactAmps = 1.2f;  // Config::Hat::homingCurrentAmps

// A stop on the positive side with the servo's target `errorMm` beyond it:
// the press eases as the command steps back out (negative offsets). The
// reading is the supply current. pressSign is the sign the output reads with
// while the servo pushes towards the positive side: +1 on the machines
// measured, -1 on one whose output reads the other way round.
struct PressedCarriage {
    float errorMm;         // how far the command stands inside the stop
    float ampsPerMm;       // stiffness of the reading
    float capAmps = 2.8f;  // what the servo's own output cap lets through
    int8_t pressSign = 1;
    float offsetMm = 0;
    float amps() const {
        const float inside = errorMm + offsetMm;  // positive offsets go further in
        if (inside <= 0) return 0.004f;
        const float value = inside * ampsPerMm;
        return value > capAmps ? capAmps : value;
    }
    float output() const { return amps() > 0.01f ? 40.0f * pressSign : 0.0f; }
};

// Runs the unload against the model; returns the last answer.
RestUnload::Step runUnload(RestUnload &unload, PressedCarriage &machine,
                           int &moves, float &furthest) {
    moves = 0;
    furthest = 0;
    for (int guard = 0; guard < 400; ++guard) {
        const auto step = unload.next(machine.amps(), machine.output());
        if (step.action != Action::Move) return step;
        machine.offsetMm = step.offsetMm;
        ++moves;
        if (std::fabs(step.offsetMm) > furthest) furthest = std::fabs(step.offsetMm);
    }
    TEST_FAIL_MESSAGE("unload never finished");
    return {Action::Fail, 0};
}
}  // namespace

void test_unload_free_carriage_starts_the_pass_at_once(void) {
    RestUnload unload(contactAmps);
    const auto step = unload.next(0.004f, 0.0f);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_FLOAT(0, step.offsetMm);
    TEST_ASSERT_FALSE(unload.wasLoaded());
    // A light hold (a vertical machine carrying its own weight) is not a press.
    RestUnload light(contactAmps);
    TEST_ASSERT_TRUE(light.next(0.25f, 12.0f).action == Action::Proceed);
    TEST_ASSERT_FALSE(light.wasLoaded());
}

void test_unload_one_step_frees_the_measured_press(void) {
    // Test Rig Thailand, 2026-12-10: 2.52 A at rest with output +47.7 %,
    // pressing backward; one 0.5 mm step forward read 0.13 A.
    RestUnload unload(contactAmps);
    auto step = unload.next(2.52f, 47.7f);
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, step.offsetMm);  // away from a positive push
    TEST_ASSERT_TRUE(unload.wasLoaded());
    step = unload.next(0.128f, 13.7f);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, step.offsetMm);  // it stays where it came free
    // Asked again, the answer stands.
    TEST_ASSERT_TRUE(unload.next(2.0f, 40.0f).action == Action::Proceed);
}

void test_unload_steps_the_other_way_for_a_negative_output(void) {
    RestUnload unload(contactAmps);
    const auto step = unload.next(1.6f, -30.0f);
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, step.offsetMm);
}

void test_unload_keeps_stepping_until_the_reading_falls(void) {
    // 3.2 mm inside the stop: seven steps of 0.5 mm.
    PressedCarriage machine{3.2f, 3.0f};
    RestUnload unload(contactAmps);
    int moves;
    float furthest;
    const auto step = runUnload(unload, machine, moves, furthest);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_INT(7, moves);
    TEST_ASSERT_EQUAL_FLOAT(-3.5f, step.offsetMm);
    TEST_ASSERT_TRUE(machine.amps() <= 0.3f);
}

void test_unload_turns_round_when_the_reading_rises(void) {
    // A machine whose output reads the other way round: the first step goes
    // into the stop, the reading rises, and the steps are taken back before
    // the other way is tried.
    PressedCarriage machine{0.4f, 3.0f};
    machine.pressSign = -1;
    RestUnload unload(contactAmps);
    auto step = unload.next(machine.amps(), machine.output());  // 1.2 A, output -40
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, step.offsetMm);   // taken for the way out
    step = unload.next(2.7f, -55.0f);               // it was the way in
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, step.offsetMm);   // back where it stood
    step = unload.next(1.2f, -40.0f);
    TEST_ASSERT_TRUE(step.action == Action::Move);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, step.offsetMm);  // now the other way
    step = unload.next(0.004f, 0.0f);
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_FLOAT(-0.5f, step.offsetMm);
}

void test_unload_is_bounded_and_fails_when_the_load_does_not_fall(void) {
    // Saturated at the servo's cap whatever the command does: both ways are
    // swept to 20 mm and no further, the steps are taken back, and the run
    // fails because the reading is still an end-stop reading.
    PressedCarriage machine{500.0f, 3.0f};
    RestUnload unload(contactAmps);
    int moves;
    float furthest;
    const auto step = runUnload(unload, machine, moves, furthest);
    TEST_ASSERT_TRUE(step.action == Action::Fail);
    TEST_ASSERT_EQUAL_FLOAT(20.0f, furthest);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, step.offsetMm);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, machine.offsetMm);
    TEST_ASSERT_EQUAL_INT(2 * (40 + 1), moves);  // two sweeps, each taken back
    // It stays failed.
    TEST_ASSERT_TRUE(unload.next(0.0f, 0.0f).action == Action::Fail);
}

void test_unload_lets_a_steady_load_below_the_contact_threshold_through(void) {
    // A constant 0.6 A that neither way changes (a heavy load carried at
    // rest) cannot be taken for an end stop at 1.2 A: the pass may start,
    // from where the carriage stood.
    RestUnload unload(contactAmps);
    RestUnload::Step step{Action::Move, 0};
    int moves = 0;
    for (; moves < 400; ++moves) {
        step = unload.next(0.6f, 20.0f);
        if (step.action != Action::Move) break;
        TEST_ASSERT_TRUE(std::fabs(step.offsetMm) <= 20.0f);
    }
    TEST_ASSERT_TRUE(step.action == Action::Proceed);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, step.offsetMm);
    TEST_ASSERT_EQUAL_INT(82, moves);
}

void test_unload_fails_on_a_reading_it_cannot_judge(void) {
    RestUnload nan(contactAmps);
    TEST_ASSERT_TRUE(nan.next(NAN, 10.0f).action == Action::Fail);
    RestUnload output(contactAmps);
    TEST_ASSERT_TRUE(output.next(2.0f, NAN).action == Action::Fail);
    homing_logic::UnloadTuning broken;
    broken.stepMm = 0;
    RestUnload tuning(contactAmps, broken);
    TEST_ASSERT_TRUE(tuning.next(2.0f, 10.0f).action == Action::Fail);
}

int main(int argc, char **argv) {
    UNITY_BEGIN();

    RUN_TEST(test_isCurrentOverLimit_above_threshold);
    RUN_TEST(test_isCurrentOverLimit_below_threshold);
    RUN_TEST(test_isCurrentOverLimit_exactly_at_threshold);

    RUN_TEST(test_calculateMeasuredStroke_positive_position);
    RUN_TEST(test_calculateMeasuredStroke_negative_position);
    RUN_TEST(test_calculateMeasuredStroke_clamped_to_max);

    RUN_TEST(test_final_home_park_uses_millimetres_from_retracted_reference);
    RUN_TEST(test_final_home_park_stays_in_calibrated_travel);
    RUN_TEST(test_first_pass_uses_measured_return_independent_of_park_setting);

    RUN_TEST(test_sensorless_seek_requires_contact_before_travel_ends);
    RUN_TEST(test_isHomingTimedOut_not_timed_out);
    RUN_TEST(test_isHomingTimedOut_timed_out);

    RUN_TEST(test_isStrokeTooShort_above_min);
    RUN_TEST(test_isStrokeTooShort_below_min);
    RUN_TEST(test_isStrokeTooShort_equal_to_min);

    RUN_TEST(test_unload_free_carriage_starts_the_pass_at_once);
    RUN_TEST(test_unload_one_step_frees_the_measured_press);
    RUN_TEST(test_unload_steps_the_other_way_for_a_negative_output);
    RUN_TEST(test_unload_keeps_stepping_until_the_reading_falls);
    RUN_TEST(test_unload_turns_round_when_the_reading_rises);
    RUN_TEST(test_unload_is_bounded_and_fails_when_the_load_does_not_fall);
    RUN_TEST(test_unload_lets_a_steady_load_below_the_contact_threshold_through);
    RUN_TEST(test_unload_fails_on_a_reading_it_cannot_judge);

    return UNITY_END();
}
