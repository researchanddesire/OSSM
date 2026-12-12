#include <unity.h>

#include <cmath>
#include <cstdint>

#include "auto_depth_logic.h"

void setUp() {}
void tearDown() {}

using namespace auto_depth;

void test_approach_cap_is_warm_ups_at_the_approach_speed() {
    // Floor at 15 mm/s is 9.5 %; Warm Up's 30 % setting is about 7.6 % of
    // the way from there to the drive's own cap.
    const float own30 = warmUpCapPercent(30.0f, NAN, 15.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 11.07f, own30);
    const float own60 = warmUpCapPercent(60.0f, NAN, 15.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 13.36f, own60);
    // Gentle: under anything the pressure hold presses with at its top.
    TEST_ASSERT_TRUE(own60 < 15.0f);
    // An unknown own cap counts as 30 %.
    TEST_ASSERT_FLOAT_WITHIN(0.01f, own30, warmUpCapPercent(0, NAN, 15.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, own30, warmUpCapPercent(NAN, NAN, 15.0f));
    // At another supply the drive's own cap is taken at the reference
    // supply first (drive_cap::settingPercent), as Warm Up Mode does.
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 9.5f + (37.5f - 9.5f) * 0.0765f, warmUpCapPercent(30.0f, 24.0f, 15.0f));
}

void test_override_wins_and_is_bounded() {
    Config c;
    // Warm Up's 11-13 % trails in free travel: the pressure hold's 20 % floor.
    TEST_ASSERT_EQUAL_FLOAT(c.contact.approachCapPercent, approachCapPercent(c, 30, NAN));
    TEST_ASSERT_EQUAL_FLOAT(20, approachCapPercent(c, 60, NAN));
    c.contact.approachCapPercent = 10;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, warmUpCapPercent(30, NAN, c.approachMmS), approachCapPercent(c, 30, NAN));
    c.capOverridePercent = 10;
    TEST_ASSERT_EQUAL_FLOAT(10, approachCapPercent(c, 30, NAN));
    c.capOverridePercent = 50;
    TEST_ASSERT_EQUAL_FLOAT(25, approachCapPercent(c, 30, NAN));
    c.capOverridePercent = 1;
    TEST_ASSERT_EQUAL_FLOAT(6, approachCapPercent(c, 30, NAN));
}

void test_contact_point_prefers_the_following_error() {
    // Target 120 mm, carriage 3 mm behind it.
    TEST_ASSERT_EQUAL_FLOAT(117, contactPointMm(120, 3, 116));
    // No fresh error: the measured position.
    TEST_ASSERT_EQUAL_FLOAT(116, contactPointMm(120, NAN, 116));
    TEST_ASSERT_TRUE(std::isnan(contactPointMm(120, NAN, NAN)));
    TEST_ASSERT_EQUAL_FLOAT(116, contactPointMm(NAN, 3, 116));
}

void test_a_contact_near_home_is_not_a_body() {
    Config c;
    TEST_ASSERT_TRUE(tooShallow(NAN, c));
    TEST_ASSERT_TRUE(tooShallow(5, c));
    TEST_ASSERT_TRUE(tooShallow(8, c));
    TEST_ASSERT_FALSE(tooShallow(8.5f, c));
}

void test_depth_is_contact_less_margin() {
    Config c;
    TEST_ASSERT_EQUAL_FLOAT(90, depthMm(100, 10, c));
    TEST_ASSERT_EQUAL_FLOAT(100, depthMm(100, 0, c));
    // Margins are whole millimetres within 0..maxMarginMm.
    TEST_ASSERT_EQUAL_FLOAT(60, depthMm(100, 99, c));
    TEST_ASSERT_EQUAL_FLOAT(100, depthMm(100, -5, c));
    TEST_ASSERT_EQUAL_FLOAT(89, depthMm(100, 10.6f, c));
    TEST_ASSERT_EQUAL_FLOAT(90, depthMm(100, NAN, c));  // default margin
    TEST_ASSERT_EQUAL_FLOAT(0, depthMm(5, 10, c));
    TEST_ASSERT_TRUE(std::isnan(depthMm(NAN, 10, c)));
}

void test_retract_and_approach_stay_inside_the_keepout() {
    Config c;
    TEST_ASSERT_EQUAL_FLOAT(80, retractTargetMm(100, 200, c));
    TEST_ASSERT_EQUAL_FLOAT(6, retractTargetMm(15, 200, c));
    TEST_ASSERT_EQUAL_FLOAT(6, retractTargetMm(NAN, 200, c));
    TEST_ASSERT_EQUAL_FLOAT(194, approachEndMm(200, c));
    TEST_ASSERT_EQUAL_FLOAT(6, approachEndMm(10, c));
}

void test_stroke_engine_depth_counts_from_its_keepout() {
    // Rail 200 mm: Stroke Engine's deepest point is 6 + Depth x 200, at most
    // 6 + 188.
    TEST_ASSERT_EQUAL_FLOAT(47, depthPercentFor(Target::StrokeEngine, 100, 200));  // 94/200
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, depthMmOf(Target::StrokeEngine, 47, 200));
    // Rounded down: never deeper than found.
    TEST_ASSERT_TRUE(depthMmOf(Target::StrokeEngine, depthPercentFor(Target::StrokeEngine, 101, 200), 200) <= 101);
    TEST_ASSERT_EQUAL_FLOAT(0, depthPercentFor(Target::StrokeEngine, 3, 200));
    TEST_ASSERT_EQUAL_FLOAT(94, depthPercentFor(Target::StrokeEngine, 250, 200));  // 188/200
    TEST_ASSERT_TRUE(std::isnan(depthPercentFor(Target::StrokeEngine, 100, 0)));
    TEST_ASSERT_TRUE(std::isnan(depthPercentFor(Target::StrokeEngine, NAN, 200)));
}

void test_streaming_depth_is_a_share_of_the_rail() {
    TEST_ASSERT_EQUAL_FLOAT(50, depthPercentFor(Target::Streaming, 100, 200));
    TEST_ASSERT_EQUAL_FLOAT(100, depthPercentFor(Target::Streaming, 260, 200));
    TEST_ASSERT_EQUAL_FLOAT(0, depthPercentFor(Target::Streaming, -4, 200));
    TEST_ASSERT_EQUAL_FLOAT(49, depthPercentFor(Target::Streaming, 99.9f, 200));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, depthMmOf(Target::Streaming, 50, 200));
}

void test_a_found_depth_applies_only_on_its_rail() {
    Config c;
    Found f;
    TEST_ASSERT_FALSE(appliesTo(f, 200, c));
    TEST_ASSERT_TRUE(std::isnan(depthPercentFrom(f, Target::Streaming, 200, c)));
    f.valid = true;
    f.contactMm = 110;
    f.marginMm = 10;
    f.railMm = 200;
    TEST_ASSERT_TRUE(appliesTo(f, 201.5f, c));
    TEST_ASSERT_EQUAL_FLOAT(50, depthPercentFrom(f, Target::Streaming, 200, c));
    TEST_ASSERT_EQUAL_FLOAT(47, depthPercentFrom(f, Target::StrokeEngine, 200, c));
    // Homed to another rail: forgotten.
    TEST_ASSERT_FALSE(appliesTo(f, 190, c));
    TEST_ASSERT_TRUE(std::isnan(depthPercentFrom(f, Target::StrokeEngine, 190, c)));
    TEST_ASSERT_FALSE(appliesTo(f, NAN, c));
}

void test_spread_of_touches() {
    const float touches[] = {100.0f, 101.0f, 99.0f, NAN, 100.0f};
    const Spread s = spreadOf(touches, 5);
    TEST_ASSERT_EQUAL(4, s.count);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 100.0f, s.meanMm);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, s.rangeMm);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.7071f, s.sdMm);
    const Spread none = spreadOf(touches, 0);
    TEST_ASSERT_EQUAL(0, none.count);
    TEST_ASSERT_TRUE(std::isnan(none.meanMm));
}

void test_the_contact_detector_ignores_free_travel() {
    // Free travel at the approach speed with the lag a soft Stiffness gives:
    // no contact. The detector and its thresholds are the pressure hold's.
    Config c;
    pressure_hold::ContactDetector d;
    d.start(0);
    pressure_hold::ContactReading in;
    in.speedMmS = c.approachMmS;
    in.lagScale = 2.0f;
    in.forcePercent = 10;
    // Free travel: the carriage moves at about the approach speed.
    in.measuredSpeedMmS = c.approachMmS;
    for (uint32_t i = 1; i <= 100; ++i) {
        in.sequence = i;
        in.nowMs = i * 20;
        in.lagMm = 2.5f;  // under (1.5 + 0.03 x 15) x 2 = 3.9
        TEST_ASSERT_FALSE(d.sample(in, c.contact));
    }
    // Lag past the allowance while still moving is no contact.
    in.lagMm = 6.0f;
    for (uint32_t i = 101; i <= 110; ++i) {
        in.sequence = i;
        in.nowMs = i * 20;
        TEST_ASSERT_FALSE(d.sample(in, c.contact));
    }
    // A body: stopped, the lag past the allowance for three readings.
    in.measuredSpeedMmS = 0.5f;
    for (uint32_t i = 111; i <= 113; ++i) {
        in.sequence = i;
        in.nowMs = i * 20;
        in.lagMm = 5.0f;
        const bool hit = d.sample(in, c.contact);
        TEST_ASSERT_EQUAL(i == 113, hit);
    }
    TEST_ASSERT_EQUAL(pressure_hold::ContactCause::Lag, d.cause());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_approach_cap_is_warm_ups_at_the_approach_speed);
    RUN_TEST(test_override_wins_and_is_bounded);
    RUN_TEST(test_contact_point_prefers_the_following_error);
    RUN_TEST(test_a_contact_near_home_is_not_a_body);
    RUN_TEST(test_depth_is_contact_less_margin);
    RUN_TEST(test_retract_and_approach_stay_inside_the_keepout);
    RUN_TEST(test_stroke_engine_depth_counts_from_its_keepout);
    RUN_TEST(test_streaming_depth_is_a_share_of_the_rail);
    RUN_TEST(test_a_found_depth_applies_only_on_its_rail);
    RUN_TEST(test_spread_of_touches);
    RUN_TEST(test_the_contact_detector_ignores_free_travel);
    return UNITY_END();
}
