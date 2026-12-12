#include <unity.h>

#include <cmath>
#include <cstdint>
#include <initializer_list>

#include "lead_limit_logic.h"

void setUp() {}
void tearDown() {}

using namespace lead_limit;

namespace {

// A simulated machine: the pulse engine follows the governor's limit at
// `accel`, the carriage follows the command with a 17 ms lag (the drive's
// own gains) but no faster than `give` while something is in the way, and
// the governor sees each telemetry reading `delayMs` late, one every 20 ms.
struct Bench {
    Governor governor{noGrace()};
    static Tuning noGrace() {
        Tuning t;
        t.graceMs = 0;
        return t;
    }
    float offsetMm = 0;      // a free carriage that also trails by this much
    float wanted = 100;      // mm/s the pattern asked for
    float accel = 2000;      // mm/s2, the move's own
    float give = 1e9f;       // carriage speed limit while blocked
    uint32_t delayMs = 30;
    float lagScale = 1;

    uint32_t now = 0;
    float command = 0, carriage = 0, speed = 0, carriageSpeed = 0;
    float peakLead = 0, peakCarriageSpeed = 0;
    Output last;

    struct Past {
        float lag, position;
        uint32_t atMs;
    } past[64] = {};
    uint32_t ticks = 0;

    Bench() { start(100); }
    // Already cruising freely at `v`.
    void start(float v) {
        wanted = v;
        speed = v;
        carriageSpeed = v;
        command = 0.017f * lagScale * v + offsetMm;
        carriage = 0;
        for (auto &p : past) p = {command, 0, 0};
    }

    void run(uint32_t ms) {
        for (uint32_t end = now + ms; now < end; now += 5, ++ticks) {
            // Carriage.
            float want = (command - offsetMm - carriage) / (0.017f * lagScale);
            if (want > give) want = give;
            float change = want - carriageSpeed;
            const float most = 20000.0f * 0.005f;
            if (change > most) change = most;
            if (change < -most) change = -most;
            carriageSpeed += change;
            carriage += carriageSpeed * 0.005f;
            if (carriageSpeed > peakCarriageSpeed) peakCarriageSpeed = carriageSpeed;
            past[ticks % 64] = {command - carriage, carriage, now};
            // The reading the governor has: one every 20 ms, delayMs late.
            const uint32_t back = delayMs / 5;
            const uint32_t seen = ticks > back ? ticks - back : 0;
            const uint32_t reading = seen / 4 * 4;
            const Past &p = past[reading % 64];
            Input in;
            in.nowMs = now;
            in.enabled = true;
            in.sampleValid = true;
            in.sequence = reading / 4 + 1;
            in.lagMm = p.lag;
            in.measuredMm = p.position;
            in.measuredAtMs = p.atMs;
            in.commandedMmS = speed;
            in.wantedMmS = wanted;
            in.lagScale = lagScale;
            last = governor.tick(in);
            // Pulse engine.
            const float limit = last.governing ? last.speedLimitMmS : wanted;
            const float step = accel * 0.005f;
            if (speed > limit) speed = speed - step < limit ? limit : speed - step;
            else speed = speed + step > limit ? limit : speed + step;
            command += speed * 0.005f;
            if (command - carriage > peakLead) peakLead = command - carriage;
        }
    }
    float lead() const { return command - carriage; }
};

Input reading(uint32_t now, uint32_t seq, float lag, float measured, float commanded, float wanted = 100) {
    Input in;
    in.nowMs = now;
    in.enabled = true;
    in.sampleValid = true;
    in.sequence = seq;
    in.lagMm = lag;
    in.measuredMm = measured;
    in.measuredAtMs = now;
    in.commandedMmS = commanded;
    in.wantedMmS = wanted;
    return in;
}

}  // namespace

void test_a_free_carriage_is_never_governed() {
    for (float v = 20; v <= 400; v += 40) {
        Bench b;
        b.start(v);
        b.run(2000);
        TEST_ASSERT_EQUAL_UINT32(0, b.governor.engagements());
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.017f * v, b.lead());
    }
}

void test_a_soft_stiffness_is_not_governed_either() {
    Bench b;
    b.lagScale = 6;
    b.start(100);
    b.run(2000);
    TEST_ASSERT_EQUAL_UINT32(0, b.governor.engagements());
}

void test_a_carriage_that_gives_way_is_followed_a_few_mm_behind_the_command() {
    // A body gives way at 30 mm/s under a 100 mm/s command.
    Bench b;
    b.run(200);
    b.give = 30;
    b.run(3000);
    TEST_ASSERT_TRUE(b.governor.governing());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 30.0f, b.speed);
    // Allowed: 4 mm past the free lead learned at 100 mm/s (1.7 mm), which
    // is more than the trail model gives at 30 mm/s (0.9 mm).
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 1.5f, b.governor.freeLeadMm());
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 4.0f + b.governor.freeLeadMm() + 0.3f, b.lead());
    TEST_ASSERT_TRUE(b.peakLead < 9.0f);
}

void test_it_settles_without_hunting() {
    // Fast and late: the speed must settle, not swing creep to full.
    const float cases[][4] = {{30, 2000, 30, 100}, {30, 5000, 40, 200}, {100, 3000, 40, 300}, {5, 1000, 40, 60}};
    for (const auto &c : cases) {
        Bench b;
        b.give = c[0];
        b.accel = c[1];
        b.delayMs = static_cast<uint32_t>(c[2]);
        b.start(c[3]);
        b.run(200);
        b.run(2500);
        float low = 1e9f, high = 0;
        for (int i = 0; i < 200; ++i) {
            b.run(5);
            if (b.speed < low) low = b.speed;
            if (b.speed > high) high = b.speed;
        }
        TEST_ASSERT_FLOAT_WITHIN(1.0f, c[0], low);
        TEST_ASSERT_FLOAT_WITHIN(1.0f, c[0], high);
        TEST_ASSERT_TRUE(b.lead() < 4.0f + 0.03f * c[0] + 1.0f);
    }
}

void test_a_stopped_carriage_gets_a_command_at_rest_past_the_hold() {
    // Stopped dead: the command comes to rest ahead of it, past the Force
    // Limit's 3 mm hold, so the stroke is still ended there.
    Bench b;
    b.run(200);
    b.give = 0;
    b.run(1500);
    TEST_ASSERT_TRUE(b.governor.governing());
    TEST_ASSERT_EQUAL_FLOAT(Tuning{}.creepMmS, b.last.speedLimitMmS);
    TEST_ASSERT_TRUE(b.lead() > 3.0f);
    // At contact the command runs on for the reading's delay and its own
    // stopping distance: 100 mm/s x 50 ms + 2.5 mm, on top of 4 mm.
    TEST_ASSERT_TRUE(b.peakLead < 4.0f + 5.0f + 2.5f + 1.0f);
}

void test_the_pattern_speed_comes_back_when_the_body_moves_away() {
    Bench b;
    b.run(200);
    b.give = 30;
    b.run(2000);
    const float held = b.lead();
    b.give = 1e9f;
    b.peakCarriageSpeed = 0;
    b.run(1000);
    TEST_ASSERT_FALSE(b.governor.governing());
    TEST_ASSERT_EQUAL_FLOAT(100, b.speed);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 1.7f, b.lead());
    // What the carriage made up was at most the held lead.
    TEST_ASSERT_TRUE(held < 5.5f);
}

void test_free_ramps_are_never_governed() {
    // Late readings make a carriage on a steep ramp look slower than the
    // pulses; a free one never comes near the limit, so nothing changes.
    for (float accel : {2000.0f, 10000.0f, 30000.0f}) {
        Bench b;
        b.accel = accel;
        b.start(0.1f);
        b.wanted = 300;
        b.run(1000);
        b.wanted = 20;
        b.run(500);
        b.wanted = 300;
        b.run(500);
        TEST_ASSERT_EQUAL_UINT32(0, b.governor.engagements());
    }
}

void test_a_retraction_is_judged_the_other_way() {
    Governor g{Bench::noGrace()};
    // Retracting at 50 mm/s, carriage retracting at 50 too: the command is
    // behind the carriage on the extension axis (lag negative) and leads.
    // Then the carriage stops: the lag grows the other way.
    Output out = g.tick(reading(0, 1, -1.0f, 100.0f, -50));
    out = g.tick(reading(20, 2, -1.0f, 99.0f, -50));
    TEST_ASSERT_FALSE(out.governing);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, out.leadMm);
    out = g.tick(reading(40, 3, -2.0f, 99.0f, -50));
    out = g.tick(reading(60, 4, -3.0f, 99.0f, -50));
    out = g.tick(reading(80, 5, -8.0f, 99.0f, -50));
    TEST_ASSERT_TRUE(out.governing);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 8.0f, out.leadMm);
}

void test_a_creeping_command_keeps_its_direction() {
    Governor g{Bench::noGrace()};
    g.tick(reading(0, 1, 8.0f, 50.0f, 10));
    TEST_ASSERT_TRUE(g.tick(reading(20, 2, 8.0f, 50.0f, 10)).governing);
    TEST_ASSERT_TRUE(g.tick(reading(40, 3, 8.0f, 50.0f, 0)).governing);
}

void test_stale_or_missing_readings_let_go() {
    Governor g{Bench::noGrace()};
    g.tick(reading(0, 1, 8.0f, 50.0f, 10));
    TEST_ASSERT_TRUE(g.tick(reading(20, 2, 8.0f, 50.0f, 10)).governing);
    Input same = reading(40, 2, 8.0f, 50.0f, 10);
    same.measuredAtMs = 20;
    TEST_ASSERT_TRUE(g.tick(same).governing);
    same.nowMs = 100;
    TEST_ASSERT_FALSE(g.tick(same).governing);
    Input none = reading(120, 3, 8.0f, 50.0f, 10);
    none.sampleValid = false;
    TEST_ASSERT_FALSE(g.tick(none).governing);
}

void test_disabled_never_governs() {
    Governor g{Bench::noGrace()};
    Input in = reading(0, 1, 20.0f, 50.0f, 10);
    in.enabled = false;
    g.tick(in);
    in = reading(20, 2, 20.0f, 50.0f, 10);
    in.enabled = false;
    TEST_ASSERT_FALSE(g.tick(in).governing);
    TEST_ASSERT_EQUAL_UINT32(0, g.engagements());
}

void test_tuning_keeps_the_lead_above_the_hold() {
    Tuning t;
    t.leadMm = 1.0f;
    t.gainPerSecond = 500;
    t.creepMmS = -1;
    const Tuning s = sanitized(t);
    TEST_ASSERT_EQUAL_FLOAT(Tuning::minLeadMm, s.leadMm);
    TEST_ASSERT_EQUAL_FLOAT(Tuning::maxGain, s.gainPerSecond);
    TEST_ASSERT_TRUE(s.creepMmS > 0);
    // The Force Limit's hold (drive_cap PressTuning::holdLagMm) fires at 3 mm.
    TEST_ASSERT_TRUE(Tuning::minLeadMm > 3.0f);
}

void test_a_free_carriage_that_trails_far_is_learned_not_governed() {
    // A low cap or a soft drive: a free carriage 13 mm behind at cruise.
    // With the grace period the free lead is learned and nothing is governed.
    Tuning t;
    Bench b;
    b.governor = Governor(t);
    b.offsetMm = 13;
    b.start(15);
    b.run(10000);
    TEST_ASSERT_EQUAL_UINT32(0, b.governor.engagements());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 13.25f, b.governor.freeLeadMm());
    // ...and a body that then slows it is still governed, leadMm past that.
    b.give = 5;
    b.run(3000);
    TEST_ASSERT_TRUE(b.governor.governing());
    TEST_ASSERT_TRUE(b.lead() < 13.25f + 4.0f + 1.0f);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_free_carriage_is_never_governed);
    RUN_TEST(test_a_soft_stiffness_is_not_governed_either);
    RUN_TEST(test_a_carriage_that_gives_way_is_followed_a_few_mm_behind_the_command);
    RUN_TEST(test_it_settles_without_hunting);
    RUN_TEST(test_a_stopped_carriage_gets_a_command_at_rest_past_the_hold);
    RUN_TEST(test_the_pattern_speed_comes_back_when_the_body_moves_away);
    RUN_TEST(test_free_ramps_are_never_governed);
    RUN_TEST(test_a_retraction_is_judged_the_other_way);
    RUN_TEST(test_a_creeping_command_keeps_its_direction);
    RUN_TEST(test_stale_or_missing_readings_let_go);
    RUN_TEST(test_disabled_never_governs);
    RUN_TEST(test_tuning_keeps_the_lead_above_the_hold);
    RUN_TEST(test_a_free_carriage_that_trails_far_is_learned_not_governed);
    return UNITY_END();
}
