// Stroke Engine where an OSSM HAT has the servo in serial control: the
// simulated OSSM of test_guarded_moves, with the serial side of the real
// motorMotion.cpp.

#define CONFIG_IDF_TARGET_ESP32 1
#include "../test_guarded_moves/ossm.cpp"

#include "unity.h"

namespace {
// The most that the servo gets there, in mm/s and mm/s2.
constexpr double serialSpeed = 25, serialBrake = 1000;
}  // namespace

void setUp() {}
void tearDown() {}

// Speed 0 anywhere in a stroke, and then a new speed. The stop takes the
// stroke's own brake, and it is over once the carriage stands.
void test_stop_ends_and_the_next_speed_plays() {
    using namespace ossm;
    for (const double speed : {5, 10, 12, 15, 20, 40}) {
        for (int mm = 5; mm < 100; mm += 5) {
            char what[64];
            std::snprintf(what, sizeof what, "%.0f %% at %d mm", speed, mm);
            begin();
            TEST_ASSERT_TRUE(motorMotionUsesSerial());
            Strokes strokes(100, speed);
            for (int ms = 0; ms < 60000 && carriageMm() < mm; ++ms) runMs(1);
            const double from = carriageMm(), brakes = std::min(brake(), serialBrake);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(1, mm, from, what);
            // Somebody who waits for it for 2 s presses the emergency stop.
            const uint32_t emergencyAt = nowMs() + 2000;
            everyMs = [=] { if (nowMs() == emergencyAt) ++owner; };
            TEST_ASSERT_LESS_THAN_DOUBLE_MESSAGE(1000 * serialSpeed / brakes + 150, strokes.stop(), what);
            const double at = carriageMm();
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(serialSpeed * serialSpeed / 2 / brakes + 0.1, from, at, what);
            runMs(200);
            TEST_ASSERT_DOUBLE_WITHIN_MESSAGE(0.05, at, carriageMm(), what);
            strokes.start(speed);
            double most = 0;
            for (int ms = 0; ms < 1000; ++ms) runMs(1), most = std::max(most, std::fabs(carriageMm() - at));
            TEST_ASSERT_GREATER_THAN_DOUBLE_MESSAGE(1, most, what);
        }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_stop_ends_and_the_next_speed_plays);
    return UNITY_END();
}
