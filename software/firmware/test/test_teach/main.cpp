#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "drawn_waveform.h"
#include "streaming_logic.h"
#include "teach_logic.h"

void setUp() {}
void tearDown() {}

using namespace teach;

namespace {
constexpr float pi = 3.14159265f;

// A log of `seconds` of a hand stroking between `lo` and `hi` mm at `hz`,
// with `stillMs` of standing at `lo` before and after.
std::vector<int16_t> strokes(float lo, float hi, float hz, float seconds, uint32_t stillMs = 0,
                             const Config &config = Config{}) {
    std::vector<int16_t> log;
    const size_t still = stillMs / config.tickMs;
    for (size_t i = 0; i < still; ++i) log.push_back(static_cast<int16_t>(std::lround(lo * 10)));
    const size_t n = static_cast<size_t>(seconds * 1000 / config.tickMs);
    for (size_t i = 0; i < n; ++i) {
        const float t = i * config.tickMs / 1000.0f;
        const float depth = lo + (hi - lo) * 0.5f * (1 - std::cos(2 * pi * hz * t));
        log.push_back(static_cast<int16_t>(std::lround(depth * 10)));
    }
    for (size_t i = 0; i < still; ++i) log.push_back(static_cast<int16_t>(std::lround(lo * 10)));
    return log;
}
}  // namespace

void test_the_follower_keeps_the_target_on_the_carriage_inside_the_stroke() {
    const Config config;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 50, followTarget(50, 150));
    // Pushed past either end: the target stays inside the stroke.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.keepoutMm, followTarget(-5, 150));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 150 - config.keepoutMm, followTarget(170, 150));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, config.keepoutMm, followTarget(NAN, 150));
    // A deadband keeps it from chasing noise.
    TEST_ASSERT_TRUE(followDue(50, NAN));
    TEST_ASSERT_FALSE(followDue(50.1f, 50));
    TEST_ASSERT_TRUE(followDue(50.2f, 50));
    TEST_ASSERT_TRUE(followDue(49.8f, 50));
}

void test_a_lag_must_last_before_it_stops_the_recording() {
    Config config;
    uint32_t since = 0;
    TEST_ASSERT_FALSE(lagTooLarge(3, 1000, since, config));
    TEST_ASSERT_EQUAL_UINT32(0, since);
    TEST_ASSERT_FALSE(lagTooLarge(20, 1000, since, config));
    TEST_ASSERT_FALSE(lagTooLarge(-20, 1000 + config.lagForMs - 1, since, config));
    TEST_ASSERT_TRUE(lagTooLarge(20, 1000 + config.lagForMs, since, config));
    // Back inside: it starts over.
    TEST_ASSERT_FALSE(lagTooLarge(1, 1300, since, config));
    TEST_ASSERT_FALSE(lagTooLarge(20, 1400, since, config));
    // Stale readings.
    TEST_ASSERT_TRUE(readingsStale(false, 1000, 1000, config));
    TEST_ASSERT_FALSE(readingsStale(true, 1000, 1000 + config.staleMs, config));
    TEST_ASSERT_TRUE(readingsStale(true, 1000, 1001 + config.staleMs, config));
    // Stamped a few ms after the caller read the clock: fresh.
    TEST_ASSERT_FALSE(readingsStale(true, 1005, 1000, config));
}

void test_the_recorder_keeps_the_stroke_counts_excursions_and_stops_when_full() {
    Config config;
    config.maxRecordMs = 100;  // 5 ticks
    int16_t storage[10];
    Recorder recorder;
    recorder.start(storage, 10, 150, config);
    TEST_ASSERT_TRUE(recorder.add(10.04f));
    TEST_ASSERT_TRUE(recorder.add(-3));    // pushed behind home
    TEST_ASSERT_TRUE(recorder.add(160));   // pushed past the stroke
    TEST_ASSERT_TRUE(recorder.add(150.3f));  // inside the allowance
    TEST_ASSERT_TRUE(recorder.add(75));
    TEST_ASSERT_TRUE(recorder.full());
    TEST_ASSERT_FALSE(recorder.add(80));
    TEST_ASSERT_EQUAL(5, recorder.count());
    TEST_ASSERT_EQUAL_INT16(100, storage[0]);
    TEST_ASSERT_EQUAL_INT16(0, storage[1]);
    TEST_ASSERT_EQUAL_INT16(1500, storage[2]);
    TEST_ASSERT_EQUAL_INT16(1500, storage[3]);
    TEST_ASSERT_EQUAL_UINT32(2, recorder.outOfRange());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, -3, recorder.shallowestSeenMm());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 160, recorder.deepestSeenMm());
    // The capacity wins over the time limit.
    Recorder small;
    small.start(storage, 2, 150);
    TEST_ASSERT_TRUE(small.add(1));
    TEST_ASSERT_TRUE(small.add(2));
    TEST_ASSERT_FALSE(small.add(3));
}

void test_still_ends_are_trimmed() {
    const Config config;
    const auto log = strokes(40, 100, 1, 2, 1000, config);
    size_t first = 0, last = 0;
    trimmed(log.data(), log.size(), config, first, last);
    // 50 still ticks each side; the first move over 1 mm is a few ticks in.
    TEST_ASSERT_TRUE(first >= 50 - config.keepStillMs / config.tickMs);
    TEST_ASSERT_TRUE(first <= 50 + 4);
    TEST_ASSERT_TRUE(last <= log.size() - 50 + config.keepStillMs / config.tickMs);
    TEST_ASSERT_TRUE(last >= log.size() - 50 - 5);
    // A log that never moves is kept whole (and then refused for travel).
    std::vector<int16_t> still(100, 500);
    trimmed(still.data(), still.size(), config, first, last);
    TEST_ASSERT_EQUAL(0, first);
    TEST_ASSERT_EQUAL(99, last);
}

void test_one_slow_stroke_becomes_a_faithful_pattern_in_its_own_window() {
    const Config config;
    const float rail = 180;
    const auto log = strokes(40, 120, 0.5f, 2, 400, config);  // one stroke in 2 s
    Pattern pattern;
    TEST_ASSERT_EQUAL(Outcome::Ok, toPattern(log.data(), log.size(), rail, pattern, config));
    TEST_ASSERT_EQUAL(4 * 64, pattern.length);
    TEST_ASSERT_EQUAL(pattern.length, std::strlen(pattern.hex));
    // About the stroke's own length (the still ends trimmed).
    TEST_ASSERT_TRUE(pattern.periodMs >= 1900 && pattern.periodMs <= 2300);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 40, pattern.loMm);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 120, pattern.hiMm);
    // The player reads it as valid Q16.
    drawn_pattern::Waveform curve;
    TEST_ASSERT_TRUE(curve.decode(pattern.hex, pattern.length, pattern.periodMs, drawn_pattern::SampleFormat::Q16));
    // Close to the recording.
    TEST_ASSERT_TRUE(pattern.rmsErrorMm < 1.0f);
    TEST_ASSERT_TRUE(pattern.maxErrorMm < config.fidelityWarnMm);
    // The hand's peak: pi x 80 mm x 0.5 Hz = 126 mm/s.
    TEST_ASSERT_FLOAT_WITHIN(15, 126, pattern.peakMmS);
    TEST_ASSERT_FLOAT_WITHIN(2, 12.6f, pattern.realTimeSpeedPercent);
}

void test_depth_and_stroke_put_the_window_back_where_it_was_recorded() {
    const Config config;
    const float rail = 180;
    const float stepsPerMm = 20;
    const auto log = strokes(40, 120, 0.5f, 2, 0, config);
    Pattern pattern;
    TEST_ASSERT_EQUAL(Outcome::Ok, toPattern(log.data(), log.size(), rail, pattern, config));
    // The drawn player's window from those settings (drawn_pattern_motor.cpp).
    const float railSteps = rail * stepsPerMm;
    const int32_t span = streaming_logic::calculateMaxStroke(pattern.strokePercent, pattern.depthPercent, railSteps);
    const int32_t offset = streaming_logic::calculateDepthOffset(railSteps, span, pattern.depthPercent);
    const float deepestMm = (offset + span) / stepsPerMm;  // native: -offset - span
    const float shallowestMm = offset / stepsPerMm;       // native: -offset
    TEST_ASSERT_FLOAT_WITHIN(0.2f, pattern.hiMm, deepestMm);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, pattern.loMm, shallowestMm);
}

void test_the_samples_sit_on_the_players_phase() {
    // A recording that is already 64 cells of a ramp: sample i is the value
    // the player passes at phase i / 64.
    Config config;
    std::vector<int16_t> log;
    for (int i = 0; i < 640; ++i) log.push_back(static_cast<int16_t>(100 + (i < 320 ? i : 640 - i) * 2));
    Pattern pattern;
    TEST_ASSERT_EQUAL(Outcome::Ok, toPattern(log.data(), log.size(), 200, pattern, config));
    drawn_pattern::Waveform curve;
    TEST_ASSERT_TRUE(curve.decode(pattern.hex, pattern.length, pattern.periodMs, drawn_pattern::SampleFormat::Q16));
    // The deepest point is halfway through the cycle.
    TEST_ASSERT_FLOAT_WITHIN(0.02, 1.0, curve.position(0.5));
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0.0, curve.position(0.0));
    TEST_ASSERT_TRUE(pattern.rmsErrorMm < 1.0f);
}

void test_too_many_strokes_for_64_points_shows_as_poor_fidelity() {
    const Config config;
    // 30 strokes in 15 s: about two samples a stroke.
    const auto log = strokes(40, 120, 2, 15, 0, config);
    Pattern pattern;
    TEST_ASSERT_EQUAL(Outcome::Ok, toPattern(log.data(), log.size(), 180, pattern, config));
    TEST_ASSERT_TRUE(pattern.maxErrorMm > config.fidelityWarnMm);
}

void test_short_still_or_tiny_recordings_are_refused() {
    const Config config;
    Pattern pattern;
    // Under the player's 500 ms.
    auto brief = strokes(40, 120, 3, 0.3f, 0, config);
    TEST_ASSERT_EQUAL(Outcome::TooShort, toPattern(brief.data(), brief.size(), 180, pattern, config));
    // Moved under 3 mm.
    auto tiny = strokes(40, 42, 1, 2, 0, config);
    TEST_ASSERT_EQUAL(Outcome::TooLittleTravel, toPattern(tiny.data(), tiny.size(), 180, pattern, config));
    // Never moved.
    std::vector<int16_t> still(200, 400);
    TEST_ASSERT_EQUAL(Outcome::TooLittleTravel, toPattern(still.data(), still.size(), 180, pattern, config));
    // No rail.
    auto good = strokes(40, 120, 0.5f, 2, 0, config);
    TEST_ASSERT_EQUAL(Outcome::NoRoom, toPattern(good.data(), good.size(), 0, pattern, config));
    TEST_ASSERT_EQUAL(Outcome::NoRoom, toPattern(nullptr, 0, 180, pattern, config));
}

void test_a_long_recording_is_capped_at_the_players_longest_cycle() {
    Config config;
    config.maxRecordMs = 70000;
    const auto log = strokes(40, 120, 0.1f, 65, 0, config);
    Pattern pattern;
    TEST_ASSERT_EQUAL(Outcome::Ok, toPattern(log.data(), log.size(), 180, pattern, config));
    TEST_ASSERT_EQUAL_UINT32(drawn_pattern::maxPeriodMs, pattern.periodMs);
}

void test_the_home_is_doubted_when_target_and_carriage_disagree() {
    const Config config;
    TEST_ASSERT_FALSE(needsRehome(50, 50.5f, false, 3));
    TEST_ASSERT_TRUE(needsRehome(50, 52, false, 3));
    TEST_ASSERT_TRUE(needsRehome(50, 50, true, 3));
    TEST_ASSERT_TRUE(needsRehome(NAN, 50, false, 3));
    // Pushed back past home while recording.
    TEST_ASSERT_TRUE(needsRehome(50, 50, false, -4));
    TEST_ASSERT_FALSE(needsRehome(50, 50, false, -1));
    TEST_ASSERT_FALSE(needsRehome(50, 50, false, NAN));
}

void test_a_slot_is_chosen_without_replacing_a_users_pattern() {
    bool occupied[4] = {true, false, true, false};
    const char *names[4] = {"Mine", nullptr, "Taught 3", nullptr};
    TEST_ASSERT_EQUAL(1, chooseSlot(occupied, names, 4));
    occupied[1] = occupied[3] = true;
    names[1] = "Wave";
    names[3] = "Other";
    TEST_ASSERT_EQUAL(2, chooseSlot(occupied, names, 4));
    names[2] = "Favourite";
    TEST_ASSERT_EQUAL(-1, chooseSlot(occupied, names, 4));
    char name[25];
    TEST_ASSERT_EQUAL(8, slotName(2, name, sizeof(name)));
    TEST_ASSERT_EQUAL_STRING("Taught 3", name);
}

void test_names_are_stable_for_the_logs() {
    TEST_ASSERT_EQUAL_STRING("free", methodName(Method::Free));
    TEST_ASSERT_EQUAL_STRING("guided", methodName(Method::Guided));
    TEST_ASSERT_EQUAL_STRING("recording", phaseName(Phase::Recording));
    TEST_ASSERT_EQUAL_STRING("lag", stopCauseName(StopCause::Lag));
    TEST_ASSERT_EQUAL_STRING("tooLittleTravel", outcomeName(Outcome::TooLittleTravel));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_follower_keeps_the_target_on_the_carriage_inside_the_stroke);
    RUN_TEST(test_a_lag_must_last_before_it_stops_the_recording);
    RUN_TEST(test_the_recorder_keeps_the_stroke_counts_excursions_and_stops_when_full);
    RUN_TEST(test_still_ends_are_trimmed);
    RUN_TEST(test_one_slow_stroke_becomes_a_faithful_pattern_in_its_own_window);
    RUN_TEST(test_depth_and_stroke_put_the_window_back_where_it_was_recorded);
    RUN_TEST(test_the_samples_sit_on_the_players_phase);
    RUN_TEST(test_too_many_strokes_for_64_points_shows_as_poor_fidelity);
    RUN_TEST(test_short_still_or_tiny_recordings_are_refused);
    RUN_TEST(test_a_long_recording_is_capped_at_the_players_longest_cycle);
    RUN_TEST(test_the_home_is_doubted_when_target_and_carriage_disagree);
    RUN_TEST(test_a_slot_is_chosen_without_replacing_a_users_pattern);
    RUN_TEST(test_names_are_stable_for_the_logs);
    return UNITY_END();
}
