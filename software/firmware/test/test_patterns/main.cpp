// ┌──────────────────────────────────────────────────────────────────────────┐
// │ STROKE ENGINE PATTERNS — UNIT TESTS                                    │
// │                                                                        │
// │ Tests for lib/StrokeEngine/src/pattern.h:                              │
// │   SimpleStroke       — Trapezoidal 1/3-1/3-1/3 profile                 │
// │   TeasingPounding    — In/out speed ratio via sensation                 │
// │   RoboStroke         — Acceleration profile via sensation               │
// │   HalfnHalf          — Alternating half/full strokes                    │
// │   Deeper             — Ramping insertion depth                          │
// │   StopNGo            — Pauses between stroke series                    │
// │   Insist             — Fractional stroke with position bias            │
// │                                                                        │
// │ All 7 concrete patterns derived from Pattern base class.               │
// └──────────────────────────────────────────────────────────────────────────┘

#include <ArduinoFake.h>
#include <unity.h>

#include <vector>

using namespace fakeit;

#include "force_limit_logic.h"
#include "pattern.h"

// ─── Helpers ──────────────────────────────────────────────────────────────

void setupPattern(Pattern& p, int stroke, int depth, float timeOfStroke, float sensation) {
    p.setStroke(stroke);
    p.setDepth(depth);
    p.setTimeOfStroke(timeOfStroke);
    p.setSensation(sensation);
}

// Arduino map() is mocked by ArduinoFake; we supply a real implementation
static long realMap(long x, long in_min, long in_max, long out_min, long out_max) {
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void setUp(void) {
    ArduinoFakeReset();
    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);

    // map() — redirect to real implementation
    When(Method(ArduinoFake(), map)).AlwaysDo(
        [](long x, long in_min, long in_max, long out_min, long out_max) -> long {
            return realMap(x, in_min, in_max, out_min, out_max);
        });

    // Serial.println overloads used by DEBUG_PATTERN
    When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const String&))).AlwaysReturn(0);
    When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const char[]))).AlwaysReturn(0);
}

void tearDown(void) {}

// ═══════════════════════════════════════════════════════════════════════════
// SimpleStroke
// ═══════════════════════════════════════════════════════════════════════════

void test_simple_even_index_moves_to_depth() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(5000, m.stroke);
}

void test_simple_odd_index_moves_out() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(5000 - 1000, m.stroke);
}

void test_simple_speed_formula() {
    SimpleStroke p("Simple Stroke");
    // timeOfStroke = 2.0 → internally halved to 1.0
    // speed = 1.5 * stroke / halfTime = 1.5 * 1000 / 1.0 = 1500
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, m.speed);
}

void test_simple_acceleration_formula() {
    SimpleStroke p("Simple Stroke");
    // halfTime = 1.0, speed = 1500
    // accel = 3.0 * 1500 / 1.0 = 4500
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(4500, m.acceleration);
}

void test_simple_sensation_has_no_effect() {
    SimpleStroke p1("Simple Stroke");
    SimpleStroke p2("Simple Stroke");
    setupPattern(p1, 1000, 5000, 2.0, 0);
    setupPattern(p2, 1000, 5000, 2.0, 75);
    motionParameter m1 = p1.nextTarget(0);
    motionParameter m2 = p2.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(m1.speed, m2.speed);
    TEST_ASSERT_EQUAL_INT(m1.acceleration, m2.acceleration);
    TEST_ASSERT_EQUAL_INT(m1.stroke, m2.stroke);
}

void test_simple_alternates_direction() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(0).stroke);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(2).stroke);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(3).stroke);
}

void test_simple_zero_stroke_gives_zero_speed() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 0, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(0, m.speed);
    TEST_ASSERT_EQUAL_INT(0, m.acceleration);
}

void test_simple_skip_is_false() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_FALSE(m.skip);
}

void test_simple_name() {
    SimpleStroke p("Simple Stroke");
    TEST_ASSERT_EQUAL_STRING("Simple Stroke", p.getName());
}

void test_simple_various_stroke_values() {
    SimpleStroke p("Simple Stroke");
    setupPattern(p, 2000, 8000, 4.0, 0);
    // halfTime = 2.0, speed = 1.5 * 2000 / 2.0 = 1500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, m.speed);
    TEST_ASSERT_EQUAL_INT(8000, m.stroke);
}

// ═══════════════════════════════════════════════════════════════════════════
// TeasingPounding
// ═══════════════════════════════════════════════════════════════════════════

void test_teasing_zero_sensation_equal_speed() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    // With sensation=0, fscale returns 1.0, so fastStroke = 0.5*2.0/1.0 = 1.0
    // in and out times are both 1.0
    TEST_ASSERT_EQUAL_INT(mIn.speed, mOut.speed);
}

void test_teasing_positive_sensation_in_faster() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, 50);
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    // Positive sensation → in-stroke faster → higher speed on even index
    TEST_ASSERT_TRUE(mIn.speed > mOut.speed);
}

void test_teasing_negative_sensation_out_faster() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, -50);
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    // Negative sensation → out-stroke faster → higher speed on odd index
    TEST_ASSERT_TRUE(mOut.speed > mIn.speed);
}

void test_teasing_even_stroke_is_depth() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(5000, m.stroke);
}

void test_teasing_odd_stroke_is_depth_minus_stroke() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(4000, m.stroke);
}

void test_teasing_max_positive_sensation_speed_ratio() {
    TeasingPounding p("Teasing or Pounding");
    // sensation=100 → fscale(0,100,1,5,100,0) = 5.0
    // fastStroke = 0.5 * 2.0 / 5.0 = 0.2
    // inStroke = 0.2, outStroke = 2.0 - 0.2 = 1.8
    // inSpeed = 1.5 * 1000 / 0.2 = 7500
    // outSpeed = 1.5 * 1000 / 1.8 = 833
    setupPattern(p, 1000, 5000, 2.0, 100);
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_INT_WITHIN(1, 7500, mIn.speed);
    TEST_ASSERT_EQUAL_INT(int(1.5 * 1000 / 1.8), mOut.speed);
}

void test_teasing_skip_is_false() {
    TeasingPounding p("Teasing or Pounding");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_FALSE(p.nextTarget(0).skip);
}

void test_teasing_name() {
    TeasingPounding p("Teasing or Pounding");
    TEST_ASSERT_EQUAL_STRING("Teasing or Pounding", p.getName());
}

void test_teasing_speed_increases_with_sensation() {
    TeasingPounding p1("TP");
    TeasingPounding p2("TP");
    setupPattern(p1, 1000, 5000, 2.0, 20);
    setupPattern(p2, 1000, 5000, 2.0, 80);
    // Higher sensation → faster in-stroke
    motionParameter m1 = p1.nextTarget(0);
    motionParameter m2 = p2.nextTarget(0);
    TEST_ASSERT_TRUE(m2.speed > m1.speed);
}

void test_teasing_alternates_position() {
    TeasingPounding p("TP");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(0).stroke);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(2).stroke);
}

// ═══════════════════════════════════════════════════════════════════════════
// RoboStroke
// ═══════════════════════════════════════════════════════════════════════════

void test_robo_zero_sensation_standard_trapezoidal() {
    RoboStroke p("Robo Stroke");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // _x = 1/3, halfTime = 1.0
    // speed = 1000 / ((1 - 1/3) * 1.0) = 1000 / 0.6667 = 1500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, m.speed);
}

void test_robo_zero_sensation_matches_simple_stroke() {
    RoboStroke r("Robo");
    SimpleStroke s("Simple");
    setupPattern(r, 1000, 5000, 2.0, 0);
    setupPattern(s, 1000, 5000, 2.0, 0);
    motionParameter mr = r.nextTarget(0);
    motionParameter ms = s.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(ms.speed, mr.speed);
}

void test_robo_positive_sensation_x_approaches_half() {
    RoboStroke p("Robo");
    // sensation=100 → _x = fscale(0,100,1/3,0.5,100,0) = 0.5
    // speed = 1000 / ((1 - 0.5) * 1.0) = 2000
    setupPattern(p, 1000, 5000, 2.0, 100);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(2000, m.speed);
}

void test_robo_negative_sensation_x_approaches_005() {
    RoboStroke p("Robo");
    // sensation=-100 → _x = fscale(0,100,1/3,0.05,100,0) = 0.05
    // speed = 1000 / ((1 - 0.05) * 1.0) = 1000 / 0.95 = 1052
    setupPattern(p, 1000, 5000, 2.0, -100);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(int(1000.0f / 0.95f), m.speed);
}

void test_robo_speed_formula_with_x() {
    RoboStroke p("Robo");
    // sensation=0 → _x = 1/3
    // speed = stroke / ((1 - _x) * halfTime) = 1000 / (2/3 * 1.0) = 1500
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    float expectedX = 1.0f / 3.0f;
    int expectedSpeed = int(1000.0f / ((1.0f - expectedX) * 1.0f));
    TEST_ASSERT_EQUAL_INT(expectedSpeed, m.speed);
}

void test_robo_acceleration_formula() {
    RoboStroke p("Robo");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m = p.nextTarget(0);
    float x = 1.0f / 3.0f;
    float halfTime = 1.0f;
    float speed = 1000.0f / ((1.0f - x) * halfTime);
    int expectedAccel = int(speed / (x * halfTime));
    TEST_ASSERT_EQUAL_INT(expectedAccel, m.acceleration);
}

void test_robo_even_moves_to_depth() {
    RoboStroke p("Robo");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(0).stroke);
}

void test_robo_odd_moves_out() {
    RoboStroke p("Robo");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
}

void test_robo_positive_sens_higher_speed_than_zero() {
    RoboStroke p1("R1");
    RoboStroke p2("R2");
    setupPattern(p1, 1000, 5000, 2.0, 0);
    setupPattern(p2, 1000, 5000, 2.0, 50);
    TEST_ASSERT_TRUE(p2.nextTarget(0).speed > p1.nextTarget(0).speed);
}

void test_robo_name() {
    RoboStroke p("Robo Stroke");
    TEST_ASSERT_EQUAL_STRING("Robo Stroke", p.getName());
}

// ═══════════════════════════════════════════════════════════════════════════
// HalfnHalf
// ═══════════════════════════════════════════════════════════════════════════

void test_halfnhalf_first_stroke_is_half() {
    HalfnHalf p("Half'n'Half");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // index=0 → _half = true, stroke = 500
    // even in-stroke: position = (depth - stroke) + stroke/2 = 4000 + 500 = 4500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(4500, m.stroke);
}

void test_halfnhalf_half_alternates_on_odd() {
    HalfnHalf p("Half'n'Half");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // index 0: _half=true, even → stroke=500, pos = 4500
    p.nextTarget(0);
    // index 1: odd → _half toggles to false, out-stroke: pos = 4000
    p.nextTarget(1);
    // index 2: _half=false, even → stroke=1000, pos = (4000) + 1000 = 5000
    motionParameter m2 = p.nextTarget(2);
    TEST_ASSERT_EQUAL_INT(5000, m2.stroke);
}

void test_halfnhalf_full_cycle_positions() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // index 0: _half=true, half in → 4500
    TEST_ASSERT_EQUAL_INT(4500, p.nextTarget(0).stroke);
    // index 1: odd, _half toggles → false, out → 4000
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
    // index 2: _half=false, full in → 5000
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(2).stroke);
    // index 3: odd, _half toggles → true, out → 4000
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(3).stroke);
    // index 4: _half=true, half in → 4500
    TEST_ASSERT_EQUAL_INT(4500, p.nextTarget(4).stroke);
}

// A remote that repeats its speed, or a setting changed on the way, makes
// Stroke Engine ask for the move it is in once more (rad-app#3875).
void test_halfnhalf_takes_turns_when_a_move_is_asked_for_again() {
    for (int again = 0; again < 8; ++again) {
        for (int times : {1, 2, 5}) {
            HalfnHalf p("HH");
            setupPattern(p, 1000, 5000, 2.0, 0);
            for (int index = 0; index < 12; ++index) {
                const int expected = index % 2 ? 4000 : index % 4 ? 5000 : 4500;
                motionParameter move = p.nextTarget(index);
                TEST_ASSERT_EQUAL_INT(expected, move.stroke);
                if (index != again) continue;
                for (int repeat = 0; repeat < times; ++repeat) {
                    p.setTimeOfStroke(2.0);
                    const motionParameter same = p.nextTarget(index);
                    TEST_ASSERT_EQUAL_INT(expected, same.stroke);
                    TEST_ASSERT_EQUAL_INT(move.speed, same.speed);
                }
            }
        }
    }
}

void test_halfnhalf_half_speed_is_lower() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // index 0: half stroke → speed uses stroke/2 = 500
    motionParameter mHalf = p.nextTarget(0);
    // After 0→1→2, _half=false, full stroke
    p.nextTarget(1);
    motionParameter mFull = p.nextTarget(2);
    TEST_ASSERT_TRUE(mFull.speed > mHalf.speed);
}

void test_halfnhalf_positive_sensation_in_faster() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 50);
    // Need to get past initial half stroke
    p.nextTarget(0);
    p.nextTarget(1);
    // index 2: _half=false (full stroke), even, in-stroke
    motionParameter mIn = p.nextTarget(2);
    // index 3: odd, out-stroke
    motionParameter mOut = p.nextTarget(3);
    TEST_ASSERT_TRUE(mIn.speed > mOut.speed);
}

void test_halfnhalf_negative_sensation_out_faster() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, -50);
    p.nextTarget(0);
    p.nextTarget(1);
    motionParameter mIn = p.nextTarget(2);
    motionParameter mOut = p.nextTarget(3);
    TEST_ASSERT_TRUE(mOut.speed > mIn.speed);
}

void test_halfnhalf_zero_sensation_equal_speed() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 0);
    p.nextTarget(0);
    p.nextTarget(1);
    motionParameter mIn = p.nextTarget(2);
    motionParameter mOut = p.nextTarget(3);
    // With full stroke, both should use same speed
    TEST_ASSERT_EQUAL_INT(mIn.speed, mOut.speed);
}

void test_halfnhalf_out_stroke_always_depth_minus_stroke() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 0);
    p.nextTarget(0);
    // All odd strokes go to depth - stroke
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
    p.nextTarget(2);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(3).stroke);
}

void test_halfnhalf_name() {
    HalfnHalf p("Half'n'Half");
    TEST_ASSERT_EQUAL_STRING("Half'n'Half", p.getName());
}

void test_halfnhalf_skip_is_false() {
    HalfnHalf p("HH");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_FALSE(p.nextTarget(0).skip);
}

// ═══════════════════════════════════════════════════════════════════════════
// Deeper
// ═══════════════════════════════════════════════════════════════════════════

void test_deeper_amplitude_ramps_up() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // sensation=0 → countStrokesForRamp = map(0, 0, 100, 11, 32) = 11
    // slope = 1000 / 11 = 90 (int division)
    // cycleIndex for index 0: (0/2) % 11 + 1 = 1 → amplitude = 90
    // cycleIndex for index 2: (2/2) % 11 + 1 = 2 → amplitude = 180
    motionParameter m0 = p.nextTarget(0);
    motionParameter m2 = p.nextTarget(2);
    TEST_ASSERT_TRUE(m2.stroke > m0.stroke);
}

void test_deeper_cycle_index_calculation() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // countStrokesForRamp = 11, slope = 90
    // index 0: cycleIndex = 1, amplitude = 90
    // in-stroke: (5000 - 1000) + 90 = 4090
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(4090, m.stroke);
}

void test_deeper_odd_stroke_always_at_base() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // Odd strokes always return depth - stroke = 4000
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(1).stroke);
    TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(3).stroke);
}

void test_deeper_speed_scales_with_amplitude() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    motionParameter m0 = p.nextTarget(0);
    motionParameter m2 = p.nextTarget(2);
    // Higher cycleIndex → larger amplitude → higher speed
    TEST_ASSERT_TRUE(m2.speed > m0.speed);
}

void test_deeper_negative_sensation_fewer_ramp_strokes() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // countStrokesForRamp = map(-100, -100, 0, 2, 11) = 2
    // slope = 1000 / 2 = 500
    // index 0: cycleIndex=1, amplitude=500 → pos = 4000+500 = 4500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(4500, m.stroke);
}

void test_deeper_positive_sensation_more_ramp_strokes() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 100);
    // countStrokesForRamp = map(100, 0, 100, 11, 32) = 32
    // slope = 1000 / 32 = 31
    // index 0: cycleIndex=1, amplitude=31 → pos = 4000+31 = 4031
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(4031, m.stroke);
}

void test_deeper_cycle_wraps_around() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // countStrokesForRamp = 2, slope = 500
    // index 0: cycleIndex = (0/2)%2+1 = 1, amp=500
    // index 2: cycleIndex = (2/2)%2+1 = 2, amp=1000
    // index 4: cycleIndex = (4/2)%2+1 = 1, amp=500 (wraps!)
    motionParameter m0 = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(5000, p.nextTarget(2).stroke);
    motionParameter m4 = p.nextTarget(4);
    TEST_ASSERT_EQUAL_INT(m0.stroke, m4.stroke);
}

void test_deeper_speed_formula() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // halfTime = 1.0, countStrokes = 2, slope = 500
    // index 0: amplitude = 500
    // speed = 1.5 * 500 / 1.0 = 750
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(750, m.speed);
}

void test_deeper_acceleration_formula() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // speed = 750, accel = 3.0 * 750 / 1.0 = 2250
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(2250, m.acceleration);
}

// Every stroke in is a part of the travel, whatever its length: with 3, 7 or 11
// parts the last one ends at the depth.
void test_deeper_ends_at_the_depth() {
    for (float sensation : {-100.0f, -80.0f, -40.0f, 0.0f, 40.0f, 100.0f}) {
        Deeper p("Deeper");
        setupPattern(p, 1000, 5000, 2.0, sensation);
        int deepest = 0, strokes = 0;
        for (int index = 0; deepest < 5000 && index < 100; index += 2, ++strokes) {
            const int in = p.nextTarget(index).stroke;
            TEST_ASSERT_GREATER_THAN_INT(deepest, in);
            deepest = in;
            TEST_ASSERT_EQUAL_INT(4000, p.nextTarget(index + 1).stroke);
        }
        TEST_ASSERT_EQUAL_INT(5000, deepest);
        TEST_ASSERT_EQUAL_INT(realMap(sensation, sensation < 0 ? -100 : 0, sensation < 0 ? 0 : 100,
                                      sensation < 0 ? 2 : 11, sensation < 0 ? 11 : 32), strokes);
    }
}

// Sensation is turned from end to end in the middle of a ramp: no stroke goes
// more than one of the new parts deeper than the last, and none goes back
// before the ramp has reached the depth.
void test_deeper_goes_on_from_the_depth_it_has_reached() {
    for (int turnedAt = 2; turnedAt < 20; turnedAt += 2) {
        Deeper p("Deeper");
        setupPattern(p, 1000, 5000, 2.0, 0);
        int last = 4000;
        for (int index = 0; index < 60; ++index) {
            const bool turned = index >= turnedAt;
            if (index == turnedAt) p.setSensation(100);
            const int in = p.nextTarget(index).stroke;
            if (index % 2) continue;
            if (last < 5000) {
                TEST_ASSERT_GREATER_THAN_INT(last, in);
                // A rest of less than a hundredth goes with the last part.
                TEST_ASSERT_LESS_OR_EQUAL_INT(last + 1000 / (turned ? 32 : 11) + 1000 / 100, in);
            }
            last = in;
        }
    }
}

// A setting that arrives on the way asks for the same stroke again.
void test_deeper_asked_again_is_still_the_same_stroke() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    p.nextTarget(0);
    p.nextTarget(1);
    const int in = p.nextTarget(2).stroke;
    p.setSensation(-100);
    TEST_ASSERT_EQUAL_INT(in, p.nextTarget(2).stroke);
    p.setStroke(500);
    TEST_ASSERT_EQUAL_INT(4500 + (in - 4000) / 2, p.nextTarget(2).stroke);
}

// A new play begins at the start of the ramp, wherever the last one ended.
void test_deeper_begins_every_play_with_the_first_stroke() {
    Deeper p("Deeper");
    setupPattern(p, 1000, 5000, 2.0, 0);
    const int first = p.nextTarget(0).stroke;
    for (int index = 1; index < 7; ++index) p.nextTarget(index);
    TEST_ASSERT_EQUAL_INT(first, p.nextTarget(0).stroke);
}

void test_deeper_name() {
    Deeper p("Deeper");
    TEST_ASSERT_EQUAL_STRING("Deeper", p.getName());
}

// ═══════════════════════════════════════════════════════════════════════════
// StopNGo
// ═══════════════════════════════════════════════════════════════════════════

void test_stopngo_normal_stroke_when_not_delayed() {
    StopNGo p("Stop'n'Go");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // sensation=-100 → _delayInMillis=100, _startDelayMillis=0
    // Need millis > (0 + 100) to not be delayed
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_FALSE(m.skip);
    TEST_ASSERT_EQUAL_INT(5000, m.stroke);
}

void test_stopngo_even_moves_to_depth() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(5000, m.stroke);
}

void test_stopngo_odd_moves_out() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    // First do an even to increment _strokeIndex
    p.nextTarget(0);
    motionParameter m = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(4000, m.stroke);
}

void test_stopngo_delay_causes_skip() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // sensation=-100 → delay = map(-100, -100, 100, 100, 10000) = 100ms

    // Do a full stroke series of 1 to trigger delay
    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    p.nextTarget(0); // even: _strokeIndex becomes 1
    p.nextTarget(1); // odd: _strokeIndex(1) >= _strokeSeriesIndex(1) → _startDelay()

    // Now at time 50ms, should still be delayed (delay = 100ms)
    When(Method(ArduinoFake(), millis)).AlwaysReturn(50);
    motionParameter m = p.nextTarget(2);
    TEST_ASSERT_TRUE(m.skip);
}

void test_stopngo_delay_expires_resumes() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // delay = 100ms

    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    p.nextTarget(0);
    p.nextTarget(1); // triggers delay at millis=0

    // After delay expires (millis > startDelay + delay = 0 + 100)
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    motionParameter m = p.nextTarget(2);
    TEST_ASSERT_FALSE(m.skip);
}

void test_stopngo_speed_formula() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // halfTime = 1.0, speed = 1.5 * 1000 / 1.0 = 1500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, m.speed);
}

void test_stopngo_negative_sensation_short_delay() {
    StopNGo p("SNG");
    // sensation=-100 → delay = map(-100, -100, 100, 100, 10000) = 100ms
    setupPattern(p, 1000, 5000, 2.0, -100);

    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    p.nextTarget(0);
    p.nextTarget(1);

    // At 101ms the delay (100ms from start=0) should have expired
    When(Method(ArduinoFake(), millis)).AlwaysReturn(101);
    motionParameter m = p.nextTarget(2);
    TEST_ASSERT_FALSE(m.skip);
}

void test_stopngo_positive_sensation_long_delay() {
    StopNGo p("SNG");
    // sensation=100 → delay = map(100, -100, 100, 100, 10000) = 10000ms
    setupPattern(p, 1000, 5000, 2.0, 100);

    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    p.nextTarget(0);
    p.nextTarget(1);

    // At 5000ms, still within 10000ms delay
    When(Method(ArduinoFake(), millis)).AlwaysReturn(5000);
    motionParameter m = p.nextTarget(2);
    TEST_ASSERT_TRUE(m.skip);
}

void test_stopngo_stroke_series_increments() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // delay = 100ms

    // First series: 1 stroke
    When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    p.nextTarget(0); // even, _strokeIndex=1
    p.nextTarget(1); // odd, triggers delay, _strokeSeriesIndex becomes 2

    // After delay, second series should allow 2 strokes before delay
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    p.nextTarget(2); // even, _strokeIndex=1
    motionParameter m3 = p.nextTarget(3); // odd, _strokeIndex(1) < _strokeSeriesIndex(2) → no delay
    TEST_ASSERT_FALSE(m3.skip);

    p.nextTarget(4); // even, _strokeIndex=2
    p.nextTarget(5); // odd, _strokeIndex(2) >= _strokeSeriesIndex(2) → delay starts

    When(Method(ArduinoFake(), millis)).AlwaysReturn(201);
    motionParameter m6 = p.nextTarget(6);
    TEST_ASSERT_TRUE(m6.skip);
}

// Plays Stop'n'Go the way Stroke Engine does (StrokeEngine.cpp, _stroking): a
// move takes a second, every setting that arrives on the way asks for the
// running move once more, and a pause leaves the index where it is. Counts the
// strokes of each series.
static std::vector<int> strokesPerSeries(int settingsPerMove) {
    static unsigned long nowMs;
    nowMs = 60000;
    When(Method(ArduinoFake(), millis)).AlwaysDo([]() -> unsigned long { return nowMs; });
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, 0);  // pauses of 5 s
    std::vector<int> series;
    int strokes = 0;
    for (unsigned int index = 0; series.size() < 17;) {
        const motionParameter move = p.nextTarget(index);
        if (move.skip) {
            if (strokes > 0) series.push_back(strokes);
            strokes = 0;
            nowMs += 100;
            continue;
        }
        if (index % 2 == 0) ++strokes;
        for (int setting = 0; setting < settingsPerMove; ++setting) {
            nowMs += 1000 / (settingsPerMove + 1);
            p.setTimeOfStroke(2.0);
            const motionParameter same = p.nextTarget(index);
            TEST_ASSERT_FALSE(same.skip);
            TEST_ASSERT_EQUAL_INT(move.stroke, same.stroke);
            TEST_ASSERT_EQUAL_INT(move.speed, same.speed);
        }
        nowMs += 1000 / (settingsPerMove + 1);
        ++index;
    }
    return series;
}

// A remote that repeats its speed, or a setting changed on the way, is no new
// stroke (rad-app#3875).
void test_stopngo_counts_a_stroke_once_when_it_is_asked_for_again() {
    const std::vector<int> expected = {1, 2, 3, 4, 5, 4, 3, 2, 1, 2, 3, 4, 5, 4, 3, 2, 1};
    for (int settingsPerMove : {0, 1, 2, 9}) {
        const std::vector<int> series = strokesPerSeries(settingsPerMove);
        TEST_ASSERT_EQUAL_INT_ARRAY(expected.data(), series.data(), expected.size());
    }
}

// The way out before a pause takes a slower speed at once, like every other
// move. The pause still follows it, and nothing moves in it.
void test_stopngo_takes_a_setting_on_the_way_out_before_a_pause() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, 0);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(60000);
    p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, p.nextTarget(1).speed);

    When(Method(ArduinoFake(), millis)).AlwaysReturn(60500);
    p.setTimeOfStroke(4.0);
    const motionParameter slower = p.nextTarget(1);
    TEST_ASSERT_FALSE(slower.skip);
    TEST_ASSERT_EQUAL_INT(750, slower.speed);
    TEST_ASSERT_EQUAL_INT(4000, slower.stroke);

    When(Method(ArduinoFake(), millis)).AlwaysReturn(61500);
    TEST_ASSERT_TRUE(p.nextTarget(2).skip);
    // A setting in the pause: Stroke Engine is still at the way out.
    p.setStroke(500);
    TEST_ASSERT_TRUE(p.nextTarget(1).skip);
    TEST_ASSERT_TRUE(p.nextTarget(1).skip);
    TEST_ASSERT_TRUE(p.nextTarget(2).skip);

    When(Method(ArduinoFake(), millis)).AlwaysReturn(65051);
    TEST_ASSERT_FALSE(p.nextTarget(2).skip);
}

// A longer pause set in the middle of a series is for the next pause. It must
// not hold the OSSM where it is, which can be all the way in.
void test_stopngo_does_not_stop_in_a_series_when_the_pause_gets_longer() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);  // pauses of 100 ms
    When(Method(ArduinoFake(), millis)).AlwaysReturn(60000);
    p.nextTarget(0);
    p.nextTarget(1);  // the pause begins
    When(Method(ArduinoFake(), millis)).AlwaysReturn(61000);
    TEST_ASSERT_FALSE(p.nextTarget(2).skip);  // first stroke of two

    p.setSensation(100);  // pauses of 10 s
    When(Method(ArduinoFake(), millis)).AlwaysReturn(62000);
    TEST_ASSERT_FALSE(p.nextTarget(3).skip);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(63000);
    TEST_ASSERT_FALSE(p.nextTarget(4).skip);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(64000);
    TEST_ASSERT_FALSE(p.nextTarget(5).skip);  // the next pause begins

    When(Method(ArduinoFake(), millis)).AlwaysReturn(74000);
    TEST_ASSERT_TRUE(p.nextTarget(6).skip);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(74001);
    TEST_ASSERT_FALSE(p.nextTarget(6).skip);
}

// A pause that has begun follows the setting at once, as before.
void test_stopngo_pause_follows_its_setting() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, 0);  // pauses of 5.05 s
    When(Method(ArduinoFake(), millis)).AlwaysReturn(60000);
    p.nextTarget(0);
    p.nextTarget(1);
    When(Method(ArduinoFake(), millis)).AlwaysReturn(62000);
    TEST_ASSERT_TRUE(p.nextTarget(2).skip);
    p.setSensation(100);  // 10 s
    When(Method(ArduinoFake(), millis)).AlwaysReturn(66000);
    TEST_ASSERT_TRUE(p.nextTarget(2).skip);
    p.setSensation(-100);  // 100 ms
    TEST_ASSERT_FALSE(p.nextTarget(2).skip);
}

void test_stopngo_name() {
    StopNGo p("Stop'n'Go");
    TEST_ASSERT_EQUAL_STRING("Stop'n'Go", p.getName());
}

void test_stopngo_skip_is_false_initially() {
    StopNGo p("SNG");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // Must exceed _startDelayMillis(0) + _delayInMillis(100)
    When(Method(ArduinoFake(), millis)).AlwaysReturn(200);
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_FALSE(m.skip);
}

// ═══════════════════════════════════════════════════════════════════════════
// Insist
// ═══════════════════════════════════════════════════════════════════════════

void test_insist_zero_sensation_like_simple() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 0);
    // strokeFraction = (100 - 0) / 100 = 1.0
    // realStroke = 1000 * 1.0 = 1000
    // sensation=0 → strokeInFront = false
    // even: (depth - stroke) + realStroke = 4000 + 1000 = 5000
    // odd: depth - stroke = 4000
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(5000, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(4000, mOut.stroke);
}

void test_insist_stroke_fraction_calculation() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 60);
    // strokeFraction = (100 - 60) / 100 = 0.4
    // realStroke = 1000 * 0.4 = 400
    // strokeInFront = true (positive)
    // even: depth = 5000
    // odd: depth - realStroke = 5000 - 400 = 4600
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(5000, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(4600, mOut.stroke);
}

void test_insist_positive_sensation_front_bias() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 50);
    // strokeFraction = 0.5, realStroke = 500
    // strokeInFront = true
    // even: depth = 5000
    // odd: depth - realStroke = 4500
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(5000, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(4500, mOut.stroke);
}

void test_insist_negative_sensation_back_bias() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, -50);
    // strokeFraction = 0.5, realStroke = 500
    // strokeInFront = false
    // even: (depth - stroke) + realStroke = 4000 + 500 = 4500
    // odd: depth - stroke = 4000
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(4500, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(4000, mOut.stroke);
}

void test_insist_speed_constant_based_on_full_stroke() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 50);
    // speed = 1.5 * stroke / halfTime = 1.5 * 1000 / 1.0 = 1500
    motionParameter m = p.nextTarget(0);
    TEST_ASSERT_EQUAL_INT(1500, m.speed);
}

void test_insist_speed_same_regardless_of_sensation() {
    Insist p1("I1");
    Insist p2("I2");
    setupPattern(p1, 1000, 5000, 2.0, 0);
    setupPattern(p2, 1000, 5000, 2.0, 80);
    TEST_ASSERT_EQUAL_INT(p1.nextTarget(0).speed, p2.nextTarget(0).speed);
}

// The shorter stroke keeps the shape of a full one: a third of its time to
// speed up, a third to slow down. That takes the speed of now, not the one of
// the move before.
void test_insist_has_its_acceleration_from_the_first_move() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 80);
    // 3 * speed / (half time * fraction) = 3 * 1500 / (1.0 * 0.2)
    TEST_ASSERT_EQUAL_INT(1500, p.nextTarget(0).speed);
    TEST_ASSERT_INT_WITHIN(1, 22500, p.nextTarget(0).acceleration);
}

void test_insist_acceleration_follows_the_speed_at_once() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 1.0, 80);
    p.nextTarget(0);
    p.nextTarget(1);
    p.setTimeOfStroke(4.0);  // a quarter of the speed
    const motionParameter slower = p.nextTarget(2);
    TEST_ASSERT_EQUAL_INT(750, slower.speed);
    TEST_ASSERT_INT_WITHIN(1, 5625, slower.acceleration);
    p.setTimeOfStroke(1.0);
    const motionParameter faster = p.nextTarget(3);
    TEST_ASSERT_EQUAL_INT(3000, faster.speed);
    TEST_ASSERT_INT_WITHIN(1, 90000, faster.acceleration);
}

// At either end of the sensation no stroke is left. The move that leads there
// can be as long as a full stroke, and is made like one.
void test_insist_goes_to_its_last_place_like_a_full_stroke() {
    for (float sensation : {100.0f, -100.0f}) {
        Insist p("Insist");
        setupPattern(p, 1000, 5000, 2.0, sensation);
        TEST_ASSERT_EQUAL_INT(4500, p.nextTarget(0).acceleration);
    }
}

void test_insist_max_sensation_tiny_stroke() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 100);
    // strokeFraction = (100 - 100) / 100 = 0.0
    // realStroke = 0
    // strokeInFront = true
    // even: depth = 5000, odd: depth - 0 = 5000
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(5000, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(5000, mOut.stroke);
}

void test_insist_negative_max_sensation_tiny_stroke() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, -100);
    // strokeFraction = 0.0, realStroke = 0
    // strokeInFront = false
    // even: (depth - stroke) + 0 = 4000
    // odd: depth - stroke = 4000
    motionParameter mIn = p.nextTarget(0);
    motionParameter mOut = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(4000, mIn.stroke);
    TEST_ASSERT_EQUAL_INT(4000, mOut.stroke);
}

void test_insist_skip_is_false() {
    Insist p("Insist");
    setupPattern(p, 1000, 5000, 2.0, 0);
    TEST_ASSERT_FALSE(p.nextTarget(0).skip);
}

void test_insist_name() {
    Insist p("Insist");
    TEST_ASSERT_EQUAL_STRING("Insist", p.getName());
}

// ═══════════════════════════════════════════════════════════════════════════
// Force limit: the stroke after a yield takes the carriage back
// ═══════════════════════════════════════════════════════════════════════════
//
// The Stroke Engine ends an extending stroke at the force limit and runs the
// pattern's next stroke from wherever the carriage stopped (StrokeEngine.cpp,
// _stroking). These walk every pattern the way that loop does, with a yield
// part-way through each extension. Extension counts up.

struct YieldWalk {
    int pushes = 0;      // strokes after a yield that went deeper
    int fallbacks = 0;   // pattern's own next target was not a retraction
    int yields = 0;
};

static unsigned long walkNowMs = 0;

static YieldWalk walkWithYields(Pattern& p, float sensation, float fraction) {
    const int stroke = 3000, depth = 5000;
    // Stop'n'Go pauses on the clock: let it run.
    walkNowMs = 0;
    When(Method(ArduinoFake(), millis)).AlwaysDo([]() -> unsigned long { return walkNowMs; });
    setupPattern(p, stroke, depth, 1.0f, sensation);
    YieldWalk walk;
    int carriage = depth - stroke;  // play starts retracted
    int strokeStart = carriage;
    bool owed = false;
    int owedStart = 0;
    unsigned int index = 0;
    for (int pass = 0; pass < 600; ++pass) {
        walkNowMs += 500;
        const motionParameter m = p.nextTarget(index);
        if (m.skip) continue;  // a pause: the carriage and the index stay
        ++index;
        int target = m.stroke;
        if (owed) {
            owed = false;
            if (!(m.stroke < carriage)) ++walk.fallbacks;
            target = force_limit::strokeAfterYield(m.stroke, carriage, owedStart);
            if (target > carriage) ++walk.pushes;
        }
        strokeStart = carriage;
        if (target > carriage) {
            // An extension: the limit stops it part of the way in.
            carriage += static_cast<int>((target - carriage) * fraction);
            owed = true;
            owedStart = strokeStart;
            ++walk.yields;
        } else {
            carriage = target;
        }
    }
    return walk;
}

template <class P> static void assertNeverPushesAfterAYield(const char* name, int expectFallbacks) {
    const float sensations[] = {-100.0f, -60.0f, 0.0f, 60.0f, 90.0f};
    const float fractions[] = {0.05f, 0.5f, 0.95f};
    int fallbacks = 0;
    for (float sensation : sensations) {
        for (float fraction : fractions) {
            P p(name);
            const YieldWalk walk = walkWithYields(p, sensation, fraction);
            // Every setting that strokes at all is cut short many times.
            if (sensation == 0.0f) TEST_ASSERT_GREATER_THAN_INT_MESSAGE(10, walk.yields, name);
            TEST_ASSERT_EQUAL_INT_MESSAGE(0, walk.pushes, name);
            fallbacks += walk.fallbacks;
        }
    }
    if (expectFallbacks == 0) TEST_ASSERT_EQUAL_INT_MESSAGE(0, fallbacks, name);
    else TEST_ASSERT_GREATER_THAN_INT_MESSAGE(0, fallbacks, name);
}

void test_every_pattern_retracts_after_a_yield() {
    // These always go back out to depth - stroke: their own next stroke is
    // the retraction wherever the carriage stopped.
    assertNeverPushesAfterAYield<SimpleStroke>("Simple Stroke", 0);
    assertNeverPushesAfterAYield<TeasingPounding>("Teasing or Pounding", 0);
    assertNeverPushesAfterAYield<RoboStroke>("Robo Stroke", 0);
    assertNeverPushesAfterAYield<HalfnHalf>("Half'n'Half", 0);
    assertNeverPushesAfterAYield<Deeper>("Deeper", 0);
    assertNeverPushesAfterAYield<StopNGo>("Stop'n'Go", 0);
}

void test_insist_goes_back_to_where_it_came_from_after_a_yield() {
    // With positive sensation Insist works a short zone at the deep end and
    // its "out" position is inside that zone. Stopped short of the zone, its
    // own next stroke would carry on in; the carriage goes back instead.
    assertNeverPushesAfterAYield<Insist>("Insist", 1);

    Insist p("Insist");
    setupPattern(p, 3000, 5000, 1.0f, 90.0f);
    const int out = p.nextTarget(1).stroke;
    TEST_ASSERT_EQUAL_INT(4700, out);  // 300 steps short of full depth
    // Stopped at 3000 on the way in from 2000: "out" is ahead of the carriage.
    TEST_ASSERT_EQUAL_INT32(2000, force_limit::strokeAfterYield(out, 3000, 2000));
    // Stopped inside the zone: the pattern's own retraction stands.
    TEST_ASSERT_EQUAL_INT32(out, force_limit::strokeAfterYield(out, 4900, out));
}

// ─── Before any setting ─────────────────────────────────────────────────

// A pattern asked for a target before StrokeEngine has handed it any setting
// makes no stroke: its "in" and "out" targets are the same point and its
// speed and acceleration are 0.
template <typename P>
static void assertFreshPatternMakesNoStroke(const char *name) {
    P p(name);
    const motionParameter in = p.nextTarget(0);
    const motionParameter out = p.nextTarget(1);
    TEST_ASSERT_EQUAL_INT_MESSAGE(in.stroke, out.stroke, name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, in.stroke, name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, in.speed, name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, out.speed, name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, in.acceleration, name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, out.acceleration, name);
}

void test_a_fresh_pattern_makes_no_stroke() {
    assertFreshPatternMakesNoStroke<SimpleStroke>("Simple Stroke");
    assertFreshPatternMakesNoStroke<TeasingPounding>("Teasing or Pounding");
    assertFreshPatternMakesNoStroke<RoboStroke>("Robo Stroke");
    assertFreshPatternMakesNoStroke<HalfnHalf>("Half'n'Half");
    assertFreshPatternMakesNoStroke<Deeper>("Deeper");
    assertFreshPatternMakesNoStroke<StopNGo>("Stop'n'Go");
    assertFreshPatternMakesNoStroke<Insist>("Insist");
}

// A name longer than the name buffer is cut short and stays terminated.
void test_a_long_pattern_name_is_cut_to_the_buffer() {
    char longName[STRING_LEN * 2];
    memset(longName, 'x', sizeof(longName) - 1);
    longName[sizeof(longName) - 1] = '\0';
    SimpleStroke p(longName);
    TEST_ASSERT_EQUAL_size_t(STRING_LEN - 1, strlen(p.getName()));
    TEST_ASSERT_EQUAL_INT(0, strncmp(longName, p.getName(), STRING_LEN - 1));
}

// ─── A stroke that is longer than the depth ─────────────────────────────

// StrokeEngine cuts it off at 0. The parts that a pattern plays are parts of
// what is left, so no stroke of theirs is without a way.
template <typename P>
static void assertPlaysInTheWindow(const char *name, float sensation) {
    P p(name);
    setupPattern(p, 1000, 400, 2.0, sensation);
    for (int index = 0; index < 70; index += 2) {
        const int in = p.nextTarget(index).stroke;
        const int out = std::max(p.nextTarget(index + 1).stroke, 0);
        TEST_ASSERT_LESS_OR_EQUAL_INT_MESSAGE(400, in, name);
        TEST_ASSERT_GREATER_THAN_INT_MESSAGE(out + 5, in, name);
    }
}

void test_a_stroke_longer_than_the_depth_still_moves() {
    for (float sensation : {-95.0f, -60.0f, -20.0f, 0.0f, 20.0f, 60.0f, 95.0f}) {
        assertPlaysInTheWindow<SimpleStroke>("Simple Stroke", sensation);
        assertPlaysInTheWindow<TeasingPounding>("Teasing or Pounding", sensation);
        assertPlaysInTheWindow<RoboStroke>("Robo Stroke", sensation);
        assertPlaysInTheWindow<HalfnHalf>("Half'n'Half", sensation);
        assertPlaysInTheWindow<Deeper>("Deeper", sensation);
        assertPlaysInTheWindow<Insist>("Insist", sensation);
    }
}

void test_parts_of_a_stroke_longer_than_the_depth() {
    HalfnHalf half("Half'n'Half");
    setupPattern(half, 1000, 400, 2.0, 0);
    TEST_ASSERT_EQUAL_INT(200, half.nextTarget(0).stroke);
    half.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(400, half.nextTarget(2).stroke);

    Deeper deeper("Deeper");
    setupPattern(deeper, 1000, 400, 2.0, -100);
    TEST_ASSERT_EQUAL_INT(200, deeper.nextTarget(0).stroke);
    deeper.nextTarget(1);
    TEST_ASSERT_EQUAL_INT(400, deeper.nextTarget(2).stroke);

    Insist rear("Insist");
    setupPattern(rear, 1000, 400, 2.0, -75);
    TEST_ASSERT_EQUAL_INT(100, rear.nextTarget(0).stroke);
    TEST_ASSERT_EQUAL_INT(0, rear.nextTarget(1).stroke);
    // A depth that is set later counts too.
    rear.setDepth(2000);
    TEST_ASSERT_EQUAL_INT(1250, rear.nextTarget(2).stroke);
    TEST_ASSERT_EQUAL_INT(1000, rear.nextTarget(3).stroke);

    Insist front("Insist");
    setupPattern(front, 1000, 400, 2.0, 75);
    TEST_ASSERT_EQUAL_INT(400, front.nextTarget(0).stroke);
    TEST_ASSERT_EQUAL_INT(300, front.nextTarget(1).stroke);
}

// ─── Runner ──────────────────────────────────────────────────────────────

int main() {
    UNITY_BEGIN();

    // SimpleStroke (~10 tests)
    RUN_TEST(test_simple_even_index_moves_to_depth);
    RUN_TEST(test_simple_odd_index_moves_out);
    RUN_TEST(test_simple_speed_formula);
    RUN_TEST(test_simple_acceleration_formula);
    RUN_TEST(test_simple_sensation_has_no_effect);
    RUN_TEST(test_simple_alternates_direction);
    RUN_TEST(test_simple_zero_stroke_gives_zero_speed);
    RUN_TEST(test_simple_skip_is_false);
    RUN_TEST(test_simple_name);
    RUN_TEST(test_simple_various_stroke_values);

    // TeasingPounding (~10 tests)
    RUN_TEST(test_teasing_zero_sensation_equal_speed);
    RUN_TEST(test_teasing_positive_sensation_in_faster);
    RUN_TEST(test_teasing_negative_sensation_out_faster);
    RUN_TEST(test_teasing_even_stroke_is_depth);
    RUN_TEST(test_teasing_odd_stroke_is_depth_minus_stroke);
    RUN_TEST(test_teasing_max_positive_sensation_speed_ratio);
    RUN_TEST(test_teasing_skip_is_false);
    RUN_TEST(test_teasing_name);
    RUN_TEST(test_teasing_speed_increases_with_sensation);
    RUN_TEST(test_teasing_alternates_position);

    // RoboStroke (~10 tests)
    RUN_TEST(test_robo_zero_sensation_standard_trapezoidal);
    RUN_TEST(test_robo_zero_sensation_matches_simple_stroke);
    RUN_TEST(test_robo_positive_sensation_x_approaches_half);
    RUN_TEST(test_robo_negative_sensation_x_approaches_005);
    RUN_TEST(test_robo_speed_formula_with_x);
    RUN_TEST(test_robo_acceleration_formula);
    RUN_TEST(test_robo_even_moves_to_depth);
    RUN_TEST(test_robo_odd_moves_out);
    RUN_TEST(test_robo_positive_sens_higher_speed_than_zero);
    RUN_TEST(test_robo_name);

    // HalfnHalf (~10 tests)
    RUN_TEST(test_halfnhalf_first_stroke_is_half);
    RUN_TEST(test_halfnhalf_half_alternates_on_odd);
    RUN_TEST(test_halfnhalf_full_cycle_positions);
    RUN_TEST(test_halfnhalf_takes_turns_when_a_move_is_asked_for_again);
    RUN_TEST(test_halfnhalf_half_speed_is_lower);
    RUN_TEST(test_halfnhalf_positive_sensation_in_faster);
    RUN_TEST(test_halfnhalf_negative_sensation_out_faster);
    RUN_TEST(test_halfnhalf_zero_sensation_equal_speed);
    RUN_TEST(test_halfnhalf_out_stroke_always_depth_minus_stroke);
    RUN_TEST(test_halfnhalf_name);
    RUN_TEST(test_halfnhalf_skip_is_false);

    // Deeper (~10 tests)
    RUN_TEST(test_deeper_amplitude_ramps_up);
    RUN_TEST(test_deeper_cycle_index_calculation);
    RUN_TEST(test_deeper_odd_stroke_always_at_base);
    RUN_TEST(test_deeper_speed_scales_with_amplitude);
    RUN_TEST(test_deeper_negative_sensation_fewer_ramp_strokes);
    RUN_TEST(test_deeper_positive_sensation_more_ramp_strokes);
    RUN_TEST(test_deeper_cycle_wraps_around);
    RUN_TEST(test_deeper_speed_formula);
    RUN_TEST(test_deeper_acceleration_formula);
    RUN_TEST(test_deeper_ends_at_the_depth);
    RUN_TEST(test_deeper_goes_on_from_the_depth_it_has_reached);
    RUN_TEST(test_deeper_asked_again_is_still_the_same_stroke);
    RUN_TEST(test_deeper_begins_every_play_with_the_first_stroke);
    RUN_TEST(test_deeper_name);

    // StopNGo (~10 tests)
    RUN_TEST(test_stopngo_normal_stroke_when_not_delayed);
    RUN_TEST(test_stopngo_even_moves_to_depth);
    RUN_TEST(test_stopngo_odd_moves_out);
    RUN_TEST(test_stopngo_delay_causes_skip);
    RUN_TEST(test_stopngo_delay_expires_resumes);
    RUN_TEST(test_stopngo_speed_formula);
    RUN_TEST(test_stopngo_negative_sensation_short_delay);
    RUN_TEST(test_stopngo_positive_sensation_long_delay);
    RUN_TEST(test_stopngo_stroke_series_increments);
    RUN_TEST(test_stopngo_counts_a_stroke_once_when_it_is_asked_for_again);
    RUN_TEST(test_stopngo_takes_a_setting_on_the_way_out_before_a_pause);
    RUN_TEST(test_stopngo_does_not_stop_in_a_series_when_the_pause_gets_longer);
    RUN_TEST(test_stopngo_pause_follows_its_setting);
    RUN_TEST(test_stopngo_name);
    RUN_TEST(test_stopngo_skip_is_false_initially);

    // Insist (~10 tests)
    RUN_TEST(test_insist_zero_sensation_like_simple);
    RUN_TEST(test_insist_stroke_fraction_calculation);
    RUN_TEST(test_insist_positive_sensation_front_bias);
    RUN_TEST(test_insist_negative_sensation_back_bias);
    RUN_TEST(test_insist_speed_constant_based_on_full_stroke);
    RUN_TEST(test_insist_speed_same_regardless_of_sensation);
    RUN_TEST(test_insist_has_its_acceleration_from_the_first_move);
    RUN_TEST(test_insist_acceleration_follows_the_speed_at_once);
    RUN_TEST(test_insist_goes_to_its_last_place_like_a_full_stroke);
    RUN_TEST(test_insist_max_sensation_tiny_stroke);
    RUN_TEST(test_insist_negative_max_sensation_tiny_stroke);
    RUN_TEST(test_insist_skip_is_false);
    RUN_TEST(test_insist_name);


    // Force limit
    RUN_TEST(test_every_pattern_retracts_after_a_yield);
    RUN_TEST(test_insist_goes_back_to_where_it_came_from_after_a_yield);

    // Before any setting
    RUN_TEST(test_a_fresh_pattern_makes_no_stroke);
    RUN_TEST(test_a_stroke_longer_than_the_depth_still_moves);
    RUN_TEST(test_parts_of_a_stroke_longer_than_the_depth);
    RUN_TEST(test_a_long_pattern_name_is_cut_to_the_buffer);

    return UNITY_END();
}
