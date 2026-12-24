#include <unity.h>

#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "held_stroke_logic.h"

void setUp() {}
void tearDown() {}

using namespace held_stroke;

namespace {

constexpr float stepsPerMm = 20.0f;
const Tuning tuning;

Carriage at(float mm, bool pressing = true) {
    Carriage carriage;
    carriage.known = true;
    carriage.pressing = pressing;
    carriage.steps = mm * stepsPerMm;
    return carriage;
}

// Distance covered `t` seconds into a rest-to-rest ramped move.
float travelled(float distance, float speed, float acceleration, float t) {
    const float whole = drive_cap::moveSeconds(distance, speed, acceleration);
    if (t <= 0) return 0;
    if (t >= whole) return distance;
    const bool triangle = distance <= speed * speed / acceleration;
    const float peak = triangle ? std::sqrt(distance * acceleration) : speed;
    const float ramp = peak / acceleration;
    if (t < ramp) return 0.5f * acceleration * t * t;
    if (t > whole - ramp) {
        const float left = whole - t;
        return distance - 0.5f * acceleration * left * left;
    }
    return 0.5f * acceleration * ramp * ramp + peak * (t - ramp);
}

// A pattern's retraction of 100 mm at 200 mm/s and 1500 mm/s2, in steps.
constexpr float idealSteps = 100 * stepsPerMm;
constexpr float speed = 200 * stepsPerMm;
constexpr float acceleration = 1500 * stepsPerMm;

void test_the_way_back_takes_as_long_as_the_patterns_own() {
    const float whole = drive_cap::moveSeconds(idealSteps, speed, acceleration);
    for (float share : {0.9f, 0.6f, 0.25f, 0.04f}) {
        const Retraction scale = retraction(idealSteps, idealSteps * share, speed, acceleration, 0);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, share, scale.speedScale);
        TEST_ASSERT_FLOAT_WITHIN(0.0001f, share, scale.accelerationScale);
        TEST_ASSERT_FLOAT_WITHIN(0.002f, whole,
                                 drive_cap::moveSeconds(idealSteps * share, speed * scale.speedScale,
                                                        acceleration * scale.accelerationScale));
    }
    // The same for a stroke too short to reach its speed.
    const float shortSteps = 8 * stepsPerMm;
    const Retraction scale = retraction(shortSteps, shortSteps * 0.5f, speed, acceleration, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, drive_cap::moveSeconds(shortSteps, speed, acceleration),
                             drive_cap::moveSeconds(shortSteps * 0.5f, speed * scale.speedScale,
                                                    acceleration * scale.accelerationScale));
}

void test_the_way_back_starts_from_rest_and_never_runs_ahead_of_the_pattern() {
    // Held 60 mm out on a stroke that would have reached 100 mm: both are
    // on their way back at once, the carriage always the slower of the two,
    // and they arrive together.
    const float held = 60 * stepsPerMm;
    const Retraction scale = retraction(idealSteps, held, speed, acceleration, 0);
    const float whole = drive_cap::moveSeconds(idealSteps, speed, acceleration);
    float lastPattern = 0, lastCarriage = 0;
    for (int step = 1; step <= 200; ++step) {
        const float t = whole * step / 200.0f;
        const float pattern = travelled(idealSteps, speed, acceleration, t);
        const float carriage = travelled(held, speed * scale.speedScale, acceleration * scale.accelerationScale, t);
        const float patternSpeed = pattern - lastPattern, carriageSpeed = carriage - lastCarriage;
        TEST_ASSERT_TRUE(carriageSpeed >= -0.01f);
        TEST_ASSERT_TRUE(carriageSpeed <= patternSpeed + 0.01f);
        // The pattern's position (from 100 mm) stays ahead of the carriage's (from 60 mm) until the end.
        TEST_ASSERT_TRUE(idealSteps - pattern >= held - carriage - 0.01f);
        lastPattern = pattern;
        lastCarriage = carriage;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.5f, held, lastCarriage);
    // From rest: a hundredth of the way in, the carriage has hardly moved.
    TEST_ASSERT_TRUE(travelled(held, speed * scale.speedScale, acceleration * scale.accelerationScale, whole / 100) <
                     0.01f * held);
}

void test_a_late_start_is_made_up_but_never_above_the_patterns_own_speed() {
    const float whole = drive_cap::moveSeconds(idealSteps, speed, acceleration);
    // A tenth late with half the way to go: still slower than the pattern, and on time.
    const Retraction late = retraction(idealSteps, idealSteps * 0.5f, speed, acceleration, whole * 0.1f);
    TEST_ASSERT_TRUE(late.speedScale > 0.5f && late.speedScale < 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.002f, whole * 0.9f,
                             drive_cap::moveSeconds(idealSteps * 0.5f, speed * late.speedScale,
                                                    acceleration * late.accelerationScale));
    // Nearly the whole way to go and late: the pattern's own speed, no more.
    const Retraction full = retraction(idealSteps, idealSteps * 0.95f, speed, acceleration, whole * 0.5f);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, full.speedScale);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, full.accelerationScale);
    // Later than the whole retraction: bounded, not a division by nothing.
    const Retraction over = retraction(idealSteps, idealSteps * 0.1f, speed, acceleration, whole * 3);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, over.speedScale);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, over.accelerationScale);
}

void test_a_longer_way_back_or_a_bad_input_keeps_the_patterns_own_speed() {
    // Back to where the extension began, past the pattern's own target.
    Retraction scale = retraction(idealSteps * 0.3f, idealSteps, speed, acceleration, 0);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, scale.speedScale);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, scale.accelerationScale);
    for (const Retraction &bad : {retraction(0, 100, speed, acceleration, 0), retraction(100, 0, speed, acceleration, 0),
                                  retraction(100, 50, 0, acceleration, 0), retraction(100, 50, speed, 0, 0),
                                  retraction(NAN, 50, speed, acceleration, 0),
                                  retraction(100, NAN, speed, acceleration, 0)}) {
        TEST_ASSERT_EQUAL_FLOAT(1.0f, bad.speedScale);
        TEST_ASSERT_EQUAL_FLOAT(1.0f, bad.accelerationScale);
    }
    // A late time that makes no sense counts as on time.
    scale = retraction(idealSteps, idealSteps * 0.5f, speed, acceleration, NAN);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, scale.speedScale);
    // Direction does not matter.
    scale = retraction(-idealSteps, -idealSteps * 0.5f, speed, acceleration, 0);
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.5f, scale.speedScale);
}

void test_scaled_values_never_reach_zero() {
    TEST_ASSERT_EQUAL_INT(2000, scaled(4000, 0.5f));
    TEST_ASSERT_EQUAL_INT(4000, scaled(4000, 1.0f));
    TEST_ASSERT_EQUAL_INT(4000, scaled(4000, 3.0f));
    TEST_ASSERT_EQUAL_INT(1, scaled(4000, 0.0f));
    TEST_ASSERT_EQUAL_INT(1, scaled(4000, -1.0f));
    TEST_ASSERT_EQUAL_INT(1, scaled(4000, 0.00001f));
    TEST_ASSERT_EQUAL_INT(4000, scaled(4000, NAN));
    TEST_ASSERT_EQUAL_INT(0, scaled(0, 0.5f));
}

void test_the_command_goes_on_ahead_of_a_carriage_that_gives_way() {
    const int32_t end = static_cast<int32_t>(100 * stepsPerMm);
    const int32_t command = static_cast<int32_t>(60 * stepsPerMm);
    // Held 3 mm behind the command: nothing moves.
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, at(57), end, stepsPerMm));
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, at(58.7f), end, stepsPerMm));
    // It has come within 1.25 mm: the command goes 2.5 mm ahead of it.
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(61.5f * stepsPerMm), followTarget(command, at(59), end, stepsPerMm));
    // Whether or not it still reads as held.
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(62.4f * stepsPerMm),
                            followTarget(command, at(59.9f, false), end, stepsPerMm));
    // Never past the stroke's own end, and never backwards.
    const int32_t nearEnd = static_cast<int32_t>(99.5f * stepsPerMm);
    TEST_ASSERT_EQUAL_INT32(end, followTarget(nearEnd, at(99), end, stepsPerMm));
    TEST_ASSERT_EQUAL_INT32(end, followTarget(end, at(99.9f), end, stepsPerMm));
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, at(59), command - 40, stepsPerMm));
    // Without a reading the command stays where it is.
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, Carriage{}, end, stepsPerMm));
    Carriage bad = at(59);
    bad.steps = NAN;
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, bad, end, stepsPerMm));
    TEST_ASSERT_EQUAL_INT32(command, followTarget(command, at(59), end, 0));
    // The lead a follow leaves is under what counts as a new hold and over
    // what counts as free.
    const drive_cap::PressTuning press;
    TEST_ASSERT_TRUE(tuning.followLeadMm < press.holdLagMm);
    TEST_ASSERT_TRUE(tuning.followBelowMm > press.releaseLagMm);
    TEST_ASSERT_TRUE(tuning.restLeadMm < press.releaseLagMm);
}

void test_the_lead_comes_out_just_before_the_turn() {
    const int32_t command = static_cast<int32_t>(60 * stepsPerMm);
    // 4 mm ahead of the carriage: back to a quarter of a millimetre ahead.
    const Unwind back = unwind(command, at(56), stepsPerMm, 0.12f, speed, acceleration);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(56.25f * stepsPerMm), back.target);
    TEST_ASSERT_EQUAL_INT32(command - back.target, back.steps);
    // From rest to rest in the time given.
    TEST_ASSERT_EQUAL_FLOAT(0.12f, back.seconds);
    TEST_ASSERT_FLOAT_WITHIN(0.004f, 0.12f,
                             drive_cap::moveSeconds(static_cast<float>(back.steps), static_cast<float>(back.speed),
                                                    static_cast<float>(back.acceleration)));
    // Already there, or no reading: no move.
    TEST_ASSERT_EQUAL_INT32(0, unwind(command, at(59.75f), stepsPerMm, 0.12f, speed, acceleration).steps);
    TEST_ASSERT_EQUAL_INT32(0, unwind(command, at(61), stepsPerMm, 0.12f, speed, acceleration).steps);
    TEST_ASSERT_EQUAL_INT32(0, unwind(command, Carriage{}, stepsPerMm, 0.12f, speed, acceleration).steps);
    TEST_ASSERT_EQUAL_INT32(command, unwind(command, Carriage{}, stepsPerMm, 0.12f, speed, acceleration).target);
    TEST_ASSERT_EQUAL_FLOAT(0.12f, unwind(command, Carriage{}, stepsPerMm, 0.12f, speed, acceleration).seconds);
    // A time that makes no sense still gives a move the motor can run.
    const Unwind quick = unwind(command, at(54), stepsPerMm, 0, 0, 0);
    TEST_ASSERT_TRUE(quick.steps > 0 && quick.speed > 0 && quick.acceleration > 0);
    // A short stroke gives the lead less time, within bounds.
    TEST_ASSERT_EQUAL_FLOAT(0.12f, unwindSeconds(2.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, 0.06f, unwindSeconds(0.3f));
    TEST_ASSERT_EQUAL_FLOAT(0.02f, unwindSeconds(0.01f));
    TEST_ASSERT_EQUAL_FLOAT(0.12f, unwindSeconds(NAN));
}

void test_the_lead_never_comes_out_faster_than_the_stroke_ran() {
    // A slow stroke (20 mm/s, 100 mm/s2) held with 6 mm of lead: in 0.12 s
    // the command would have to run at 96 mm/s, five times the pattern's
    // speed. It runs at the stroke's own speed and starts sooner instead.
    const int32_t command = static_cast<int32_t>(60 * stepsPerMm);
    const float slow = 20 * stepsPerMm, gentle = 100 * stepsPerMm;
    const Unwind back = unwind(command, at(54), stepsPerMm, 0.12f, slow, gentle);
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(slow), back.speed);
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(gentle), back.acceleration);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, drive_cap::moveSeconds(static_cast<float>(back.steps), slow, gentle), back.seconds);
    TEST_ASSERT_TRUE(back.seconds > 0.4f);
    // A short lead on the same stroke still fits the time given.
    const Unwind brief = unwind(command, at(59.5f), stepsPerMm, 0.12f, slow, gentle);
    TEST_ASSERT_EQUAL_FLOAT(0.12f, brief.seconds);
    TEST_ASSERT_TRUE(brief.speed <= static_cast<uint32_t>(slow));
}

void test_a_stroke_that_ends_on_a_held_carriage_is_treated_as_held() {
    const int32_t command = static_cast<int32_t>(60 * stepsPerMm);
    TEST_ASSERT_TRUE(heldAtEnd(command, at(58), stepsPerMm));
    // A carriage that is only settling is not held.
    TEST_ASSERT_FALSE(heldAtEnd(command, at(58, false), stepsPerMm));
    TEST_ASSERT_FALSE(heldAtEnd(command, at(59.7f), stepsPerMm));
    TEST_ASSERT_FALSE(heldAtEnd(command, Carriage{}, stepsPerMm));
}

// A carriage 50 mm out that something slows: `lagMm` behind the command at
// the reading's own time, moving out at `mmS`.
Carriage slowed(float lagMm, float mmS, float gainMmS2 = 0, uint32_t sequence = 1) {
    Carriage carriage = at(50, false);
    carriage.sequence = sequence;
    carriage.lagSteps = lagMm * stepsPerMm;
    carriage.stepsPerSecond = mmS * stepsPerMm;
    carriage.gainStepsPerSecond2 = gainMmS2 * stepsPerMm;
    return carriage;
}

void test_a_carriage_that_is_slowed_but_not_stopped_counts_as_held_back() {
    const float peak = 100 * stepsPerMm;  // a 100 mm/s stroke
    // Well behind and creeping: slowed, whatever the command is doing.
    TEST_ASSERT_TRUE(trailing(slowed(12, 30), 80 * stepsPerMm, peak, stepsPerMm));
    TEST_ASSERT_TRUE(trailing(slowed(8, 20), 0, peak, stepsPerMm));
    TEST_ASSERT_TRUE(trailing(slowed(8, -5), 0, peak, stepsPerMm));
    // A free carriage trails by 17 ms of travel: 1.7 mm at 100 mm/s, and
    // nothing once the command has stopped.
    TEST_ASSERT_FALSE(trailing(slowed(1.7f, 100), peak, peak, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(5.5f, 60), peak, peak, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(0.4f, 5), 0, peak, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(2.9f, 5), 0, peak, stepsPerMm));
    // A motor at the end of its supply voltage trails a fast pattern by tens
    // of millimetres, at speed: late, not held back (60 mm behind an
    // 838 mm/s stroke at 600 mm/s, and still 30 mm behind when the command
    // has stopped).
    const float fast = 838 * stepsPerMm;
    TEST_ASSERT_FALSE(trailing(slowed(60, 600), fast, fast, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(30, 500), 0, fast, stepsPerMm));
    // ...and the free trail of a fast stroke is not taken for it either.
    TEST_ASSERT_FALSE(trailing(slowed(20, 300), fast, fast, stepsPerMm));
    // A free carriage that cannot keep up with a short fast stroke is far
    // behind and slow too, but it is gaining speed hard (33 mm at 600 mm/s:
    // 19 mm behind at 130 mm/s, gaining 4,500 mm/s2 and more).
    const float shortFast = 600 * stepsPerMm;
    TEST_ASSERT_FALSE(trailing(slowed(19, 130, 4500), 0, shortFast, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(25, -40, 8100), 240 * stepsPerMm, shortFast, stepsPerMm));
    TEST_ASSERT_TRUE(trailing(slowed(19, 130, 400), 0, shortFast, stepsPerMm));
    // A carriage that something slows is steady, or losing speed.
    TEST_ASSERT_TRUE(trailing(slowed(9, 28, -1400), 60 * stepsPerMm, peak, stepsPerMm));
    Carriage noGain = slowed(12, 30);
    noGain.gainStepsPerSecond2 = NAN;
    TEST_ASSERT_FALSE(trailing(noGain, 0, peak, stepsPerMm));
    // Nothing is judged without readings, or without a stroke to compare with.
    Carriage blind = slowed(12, 30);
    blind.known = false;
    TEST_ASSERT_FALSE(trailing(blind, 0, peak, stepsPerMm));
    Carriage noSpeed = slowed(12, 30);
    noSpeed.stepsPerSecond = NAN;
    TEST_ASSERT_FALSE(trailing(noSpeed, 0, peak, stepsPerMm));
    Carriage noLag = slowed(12, 30);
    noLag.lagSteps = NAN;
    TEST_ASSERT_FALSE(trailing(noLag, 0, peak, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(12, 30), 0, 0, stepsPerMm));
    TEST_ASSERT_FALSE(trailing(slowed(12, 30), NAN, peak, stepsPerMm));
}

void test_a_carriage_is_slowed_only_on_two_readings_in_a_row() {
    const float peak = 100 * stepsPerMm;
    Slowed detector;
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 0, 1), 0, peak, stepsPerMm));
    // The same reading seen again on the next pass is not a second one.
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 0, 1), 0, peak, stepsPerMm));
    TEST_ASSERT_TRUE(detector.sample(slowed(8, 30, 0, 2), 0, peak, stepsPerMm));
    TEST_ASSERT_TRUE(detector.slowed());
    // One reading that says otherwise starts the count again.
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 5000, 3), 0, peak, stepsPerMm));
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 0, 4), 0, peak, stepsPerMm));
    TEST_ASSERT_TRUE(detector.sample(slowed(8, 30, 0, 5), 0, peak, stepsPerMm));
    // A new stroke starts from nothing, and so does a carriage with no readings.
    detector.reset();
    TEST_ASSERT_FALSE(detector.slowed());
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 0, 5), 0, peak, stepsPerMm));
    TEST_ASSERT_TRUE(detector.sample(slowed(8, 30, 0, 6), 0, peak, stepsPerMm));
    TEST_ASSERT_FALSE(detector.sample(Carriage{}, 0, peak, stepsPerMm));
    TEST_ASSERT_FALSE(detector.sample(slowed(8, 30, 0, 7), 0, peak, stepsPerMm));
}

void test_a_stroke_that_ends_on_a_slowed_carriage_is_treated_as_held() {
    const int32_t command = static_cast<int32_t>(58 * stepsPerMm);  // 8 mm ahead of the carriage
    TEST_ASSERT_TRUE(heldAtEnd(command, slowed(8, 25), stepsPerMm, true));
    // A carriage that is neither pressing nor slowed is only late.
    TEST_ASSERT_FALSE(heldAtEnd(command, slowed(8, 25), stepsPerMm, false));
    TEST_ASSERT_FALSE(heldAtEnd(command, slowed(8, 25), stepsPerMm));
    // ...and one that has reached the command has nothing to take out.
    TEST_ASSERT_FALSE(heldAtEnd(static_cast<int32_t>(50.3f * stepsPerMm), slowed(0.3f, 5), stepsPerMm, true));
}

void test_a_short_stroke_never_reaches_its_set_speed() {
    TEST_ASSERT_EQUAL_FLOAT(200.0f, peakSpeed(100, 200, 1500));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, std::sqrt(10.0f * 1500.0f), peakSpeed(-10, 200, 1500));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, peakSpeed(0, 200, 1500));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, peakSpeed(10, 0, 1500));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, peakSpeed(10, 200, NAN));
}

void test_the_lead_comes_out_later_for_a_carriage_that_is_still_creeping_out() {
    // 11 mm ahead on a 100 mm/s, 245 mm/s2 stroke: 0.42 s to take out from a
    // carriage that stands still.
    const int32_t command = static_cast<int32_t>(61 * stepsPerMm);
    const float strokeSpeed = 100 * stepsPerMm;
    const float strokeAcceleration = 245 * stepsPerMm;
    const Unwind still = unwind(command, at(50), stepsPerMm, 0.12f, strokeSpeed, strokeAcceleration);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.42f, still.seconds);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(50.25f * stepsPerMm), still.target);
    // Creeping out at 32 mm/s it comes to meet the command: the move is
    // aimed at where the two meet and is over in about 0.22 s.
    Carriage creeping = at(50);
    creeping.stepsPerSecond = 32 * stepsPerMm;
    const Unwind meeting = unwind(command, creeping, stepsPerMm, 0.12f, strokeSpeed, strokeAcceleration);
    TEST_ASSERT_EQUAL_UINT32(still.speed, meeting.speed);
    TEST_ASSERT_EQUAL_UINT32(still.acceleration, meeting.acceleration);
    TEST_ASSERT_FLOAT_WITHIN(0.015f, 0.22f, meeting.seconds);
    TEST_ASSERT_EQUAL_INT32(command - meeting.steps, meeting.target);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, drive_cap::moveSeconds(static_cast<float>(meeting.steps), strokeSpeed,
                                                            strokeAcceleration), meeting.seconds);
    // When the move ends the carriage (0.04 s further on than its reading
    // says, and creeping on) is a quarter of a millimetre short of it.
    const float carriageThen = creeping.steps + creeping.stepsPerSecond * (tuning.readingAgeSeconds + meeting.seconds);
    TEST_ASSERT_FLOAT_WITHIN(0.1f * stepsPerMm, 0.25f * stepsPerMm, static_cast<float>(meeting.target) - carriageThen);
    // A carriage that is pushed back, or whose speed is not known, is where its reading says.
    Carriage back = at(50);
    back.stepsPerSecond = -20 * stepsPerMm;
    const Unwind pushed = unwind(command, back, stepsPerMm, 0.12f, strokeSpeed, strokeAcceleration);
    TEST_ASSERT_EQUAL_FLOAT(still.seconds, pushed.seconds);
    TEST_ASSERT_EQUAL_INT32(still.target, pushed.target);
    // One that closes the lead by itself before the command could leaves nothing to take out.
    Carriage fast = at(50);
    fast.stepsPerSecond = 400 * stepsPerMm;
    const Unwind none = unwind(static_cast<int32_t>(52 * stepsPerMm), fast, stepsPerMm, 0.12f, strokeSpeed,
                               strokeAcceleration);
    TEST_ASSERT_EQUAL_INT32(0, none.steps);
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(52 * stepsPerMm), none.target);
}

void test_the_unwind_is_only_ever_made_longer() {
    const int32_t command = static_cast<int32_t>(60 * stepsPerMm);
    const int32_t target = static_cast<int32_t>(53.25f * stepsPerMm);  // aimed at a carriage that would be at 53 mm
    // It stopped at 51 mm instead: the move goes on to there.
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(51.25f * stepsPerMm),
                            unwindRetarget(command, target, at(51), 0.1f, stepsPerMm));
    // Pushed back to 48 mm: the command goes back with it.
    Carriage pushed = at(48);
    pushed.stepsPerSecond = -30 * stepsPerMm;
    TEST_ASSERT_EQUAL_INT32(static_cast<int32_t>(48.25f * stepsPerMm),
                            unwindRetarget(command, target, pushed, 0.1f, stepsPerMm));
    // Still creeping at 30 mm/s with 0.06 s to go: 0.04 s + 0.06 s on from
    // its reading at 50 mm it is at 53 mm, where the move is aimed.
    Carriage creeping = at(50);
    creeping.stepsPerSecond = 30 * stepsPerMm;
    TEST_ASSERT_EQUAL_INT32(target, unwindRetarget(command, target, creeping, 0.06f, stepsPerMm));
    // Faster than expected: it will be past where the move ends. The move
    // is not made shorter (the command could not stop there any more).
    Carriage quicker = at(52);
    quicker.stepsPerSecond = 60 * stepsPerMm;
    TEST_ASSERT_EQUAL_INT32(target, unwindRetarget(command, target, quicker, 0.06f, stepsPerMm));
    // Under half a millimetre short changes nothing.
    TEST_ASSERT_EQUAL_INT32(target, unwindRetarget(command, target, at(52.7f), 0.1f, stepsPerMm));
    TEST_ASSERT_EQUAL_INT32(target, unwindRetarget(command, target, Carriage{}, 0.1f, stepsPerMm));
}

void test_time_left_of_a_move_that_is_already_at_speed() {
    // 50 mm left at 100 mm/s and 500 mm/s2: 40 mm at speed, then 0.2 s of ramp.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.6f, cruisingSeconds(50, 100, 500));
    // Inside the ramp: the ramp that ends there.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.1265f, cruisingSeconds(4, 100, 500));
    TEST_ASSERT_EQUAL_FLOAT(0, cruisingSeconds(0, 100, 500));
    TEST_ASSERT_EQUAL_FLOAT(0, cruisingSeconds(50, 0, 500));
    TEST_ASSERT_EQUAL_FLOAT(0, cruisingSeconds(50, 100, 0));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.6f, cruisingSeconds(-50, 100, 500));
}

}  // namespace

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_way_back_takes_as_long_as_the_patterns_own);
    RUN_TEST(test_the_way_back_starts_from_rest_and_never_runs_ahead_of_the_pattern);
    RUN_TEST(test_a_late_start_is_made_up_but_never_above_the_patterns_own_speed);
    RUN_TEST(test_a_longer_way_back_or_a_bad_input_keeps_the_patterns_own_speed);
    RUN_TEST(test_scaled_values_never_reach_zero);
    RUN_TEST(test_the_command_goes_on_ahead_of_a_carriage_that_gives_way);
    RUN_TEST(test_the_lead_comes_out_just_before_the_turn);
    RUN_TEST(test_the_lead_never_comes_out_faster_than_the_stroke_ran);
    RUN_TEST(test_a_stroke_that_ends_on_a_held_carriage_is_treated_as_held);
    RUN_TEST(test_a_carriage_that_is_slowed_but_not_stopped_counts_as_held_back);
    RUN_TEST(test_a_carriage_is_slowed_only_on_two_readings_in_a_row);
    RUN_TEST(test_a_stroke_that_ends_on_a_slowed_carriage_is_treated_as_held);
    RUN_TEST(test_a_short_stroke_never_reaches_its_set_speed);
    RUN_TEST(test_the_lead_comes_out_later_for_a_carriage_that_is_still_creeping_out);
    RUN_TEST(test_the_unwind_is_only_ever_made_longer);
    RUN_TEST(test_time_left_of_a_move_that_is_already_at_speed);
    return UNITY_END();
}
