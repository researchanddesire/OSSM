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
    // Allowed: 4 mm past the free lead learned at 100 mm/s (1.7 mm) and its
    // 30 % margin, which is more than the trail model gives at 30 mm/s.
    const float margin = 1 + Tuning{}.marginShare;
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 1.5f, b.governor.freeLeadMm());
    TEST_ASSERT_FLOAT_WITHIN(0.6f, 4.0f + margin * b.governor.freeLeadMm(), b.lead());
    // The command eases off over the fall rate, so it overshoots a little.
    TEST_ASSERT_TRUE(b.peakLead < 10.0f);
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
        TEST_ASSERT_TRUE(b.lead() < 4.0f + (1 + Tuning{}.marginShare) * 0.03f * c[0] + 1.0f);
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
    TEST_ASSERT_TRUE(held < 6.5f);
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
    TEST_ASSERT_TRUE(b.lead() < (1 + Tuning{}.marginShare) * 13.25f + 4.0f + 1.0f);
}

// Warm Up on the bench (2026-12-12, speed 376 mm/s): the capped carriage
// tops out far below the pattern's speed and trails 20 to 47 mm with nothing
// in the way. Strokes between 25 and 153 mm, the carriage's speed capped at
// `topMmS`, a move ending at each end and the next one starting the other way.
struct WarmUpRun {
    int stops = 0;         // governed limit dropping under 20 mm/s
    float lowestLimit = 1e9f;
    float fastestRise = 0;  // mm/s per second, governed limit
    float carriageTop = 0;
};
WarmUpRun warmUp(float topMmS, float giveFromS = -1, float give = 0) {
    Tuning t;  // with the session's grace
    Governor g(t);
    const float lo = 25, hi = 153, wanted = 376, accel = 3000, carriageAccel = 4000;
    float cmd = lo, car = lo, carV = 0, speed = 0, lastLimit = 0;
    int dir = 1;
    bool moving = true, stopped = false;
    uint32_t gapUntil = 0;
    struct P {
        float lag, pos;
        uint32_t at;
    } past[64] = {};
    WarmUpRun r;
    uint32_t ticks = 0;
    for (uint32_t now = 0; now < 40000; now += 5, ++ticks) {
        const float s = now / 1000.0f;
        float want = (moving ? speed * dir : 0) + (cmd - car) / 0.04f;
        if (giveFromS >= 0 && s >= giveFromS && s < giveFromS + 1.5f && want > give) want = give;
        float ch = want - carV;
        const float most = carriageAccel * 0.005f;
        if (ch > most) ch = most;
        if (ch < -most) ch = -most;
        carV += ch;
        if (carV > topMmS) carV = topMmS;
        if (carV < -topMmS) carV = -topMmS;
        car += carV * 0.005f;
        past[ticks % 64] = {cmd - car, car, now};
        const uint32_t seen = ticks > 6 ? ticks - 6 : 0, rd = seen / 4 * 4;
        const P &p = past[rd % 64];
        Input in;
        in.nowMs = now;
        in.enabled = moving;
        in.sampleValid = true;
        in.sequence = rd / 4 + 1;
        in.lagMm = p.lag;
        in.measuredMm = p.pos;
        in.measuredAtMs = p.at;
        in.commandedMmS = speed * dir;
        in.wantedMmS = wanted;
        const Output o = g.tick(in);
        if (moving) {
            float limit = o.governing ? o.speedLimitMmS : wanted;
            if (o.governing && now > 3000) {
                if (limit < r.lowestLimit) r.lowestLimit = limit;
                if (stopped || lastLimit > 0) {
                    const float rise = (limit - lastLimit) / 0.005f;
                    if (lastLimit > 0 && rise > r.fastestRise) r.fastestRise = rise;
                }
                lastLimit = limit;
            } else {
                lastLimit = 0;
            }
            const float target = dir > 0 ? hi : lo, rem = (target - cmd) * dir;
            const float vmax = std::sqrt(std::fmax(0.0f, 2 * accel * rem));
            if (limit > vmax) limit = vmax;
            const float st = accel * 0.005f;
            speed = speed > limit ? (speed - st < limit ? limit : speed - st) : (speed + st > limit ? limit : speed + st);
            if (speed < 0.1f) speed = rem > 0.01f ? 0.1f : 0;
            cmd += speed * dir * 0.005f;
            if ((cmd - target) * dir >= 0 || rem <= 0.01f) {
                cmd = target;
                moving = false;
                speed = 0;
                gapUntil = now + 15;
            }
            const bool st0 = o.governing && o.speedLimitMmS < 20 && now > 3000;
            if (st0 && !stopped) ++r.stops;
            stopped = st0;
        } else if (now >= gapUntil) {
            moving = true;
            dir = -dir;
        }
        if (now > 3000 && std::fabs(carV) > r.carriageTop) r.carriageTop = std::fabs(carV);
    }
    return r;
}

void test_a_capped_warm_up_carriage_is_not_stopped_and_started() {
    // The old law stopped the command dead about once a stroke here (697
    // times in 11 minutes on the bench).
    for (float top : {120.0f, 160.0f, 250.0f}) {
        const WarmUpRun r = warmUp(top);
        TEST_ASSERT_TRUE(r.stops <= 1);
        // Released at no more than the rise rate (plus one tick of rounding).
        TEST_ASSERT_TRUE(r.fastestRise <= Tuning{}.riseMmS2 * 1.05f);
    }
}

void test_a_body_in_warm_up_is_still_governed() {
    // Held at 20 mm/s for 1.5 s mid-session: the command comes down to the
    // carriage rather than running on at the pattern's speed.
    const WarmUpRun r = warmUp(400, 20.3f, 20);
    TEST_ASSERT_TRUE(r.lowestLimit < 60);
}

// The firmware's governor is a global object, and before the scheduler starts
// the floating-point unit can still be off: a calculation there crashed the
// first boot in the emulator. `constexpr` proves that there is none, and the
// defaults have to be what sanitized() would make of them.
constexpr Governor atStart;

void test_the_defaults_need_no_check() {
    const Tuning &d = atStart.tuning(), s = sanitized(d);
    const float is[] = {d.leadMm, d.gainPerSecond, d.engageRoomMm, d.trailSecondsOfSpeed, d.creepMmS,
                        d.floorShare, d.marginShare, d.fallMmS2, d.riseMmS2, d.speedSmoothingSeconds,
                        d.freeShare, d.learnSeconds, d.maxFreeLeadMm};
    const float checked[] = {s.leadMm, s.gainPerSecond, s.engageRoomMm, s.trailSecondsOfSpeed, s.creepMmS,
                             s.floorShare, s.marginShare, s.fallMmS2, s.riseMmS2, s.speedSmoothingSeconds,
                             s.freeShare, s.learnSeconds, s.maxFreeLeadMm};
    TEST_ASSERT_EQUAL_FLOAT_ARRAY(checked, is, sizeof(is) / sizeof(is[0]));
    TEST_ASSERT_EQUAL_UINT32(s.turnExcuseMs, d.turnExcuseMs);
    TEST_ASSERT_EQUAL_UINT32(s.staleMs, d.staleMs);
    TEST_ASSERT_EQUAL_UINT32(s.graceMs, d.graceMs);
}

void test_only_warm_up_needs_the_lead() {
    for (bool limit : {false, true}) {
        for (bool stream : {false, true}) {
            TEST_ASSERT_FALSE(needed(false, limit, stream));
            TEST_ASSERT_EQUAL(limit || stream, needed(true, limit, stream));
        }
    }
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
    RUN_TEST(test_a_capped_warm_up_carriage_is_not_stopped_and_started);
    RUN_TEST(test_a_body_in_warm_up_is_still_governed);
    RUN_TEST(test_the_defaults_need_no_check);
    RUN_TEST(test_only_warm_up_needs_the_lead);
    return UNITY_END();
}
