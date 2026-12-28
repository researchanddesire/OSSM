// The way to a new Depth in Stroke Engine takes the speed that is set, with a
// stroke and without one. The engine and its patterns run here as they are in
// the firmware and move a carriage on a rail. Time passes in the engine's own
// waits.

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include <ArduinoFake.h>
#undef abs
#undef round
#include <unity.h>

#include "MotionAxis.h"

namespace {
constexpr double stepsPerMm = 20, travelMm = 180, maxMmPerS = 1000;

// Speeds up, brakes and turns round with the acceleration of its move, as the
// pulse library does. New values count from the next move on, and a speed or an
// acceleration of 0 is refused and leaves the one before.
class Motor : public MotionAxis {
public:
    int moves = 0;
    double mm() const { return at_ / stepsPerMm; }
    double mmPerS() const { return std::fabs(speed_) / stepsPerMm; }
    double mmPerS2() const { return acceleration_ / stepsPerMm; }
    void pass() {  // one millisecond
        constexpr double s = 1e-4;
        for (int i = 0; i < 10 && running_; ++i) {
            const double way = target_ - at_, change = acceleration_ * s;
            // The fastest from which it still comes to rest at the target.
            const double most = std::min(hz_, std::sqrt(2 * acceleration_ * std::fabs(way)));
            const double wanted = stopping_ ? 0 : std::copysign(most, way);
            speed_ += std::clamp(wanted - speed_, -change, change);
            at_ += speed_ * s;
            const bool arrived = std::fabs(target_ - at_) < 0.5 && std::fabs(speed_) <= 2 * change;
            if (arrived && !stopping_) at_ = target_;
            if (arrived || (stopping_ && speed_ == 0)) speed_ = running_ = 0;
        }
    }

    int8_t setSpeedInHz(uint32_t hz) override {
        if (hz == 0) return -1;
        nextHz_ = hz;
        return 0;
    }
    int8_t setAcceleration(int32_t acceleration) override {
        if (acceleration <= 0) return -1;
        nextAcceleration_ = acceleration;
        return 0;
    }
    uint32_t getAcceleration() override { return nextAcceleration_; }
    int8_t moveTo(int32_t target, bool) override {
        moves += target != at_;
        target_ = target;
        hz_ = nextHz_;
        acceleration_ = nextAcceleration_;
        running_ = target != at_ || speed_ != 0;
        stopping_ = false;
        return 0;
    }
    bool isRunning() override { return running_; }
    int32_t getCurrentPosition() override { return static_cast<int32_t>(std::lround(at_)); }
    void setCurrentPosition(int32_t position) override { at_ = position; }
    void stopMove() override { stopping_ = true; }
    void forceStop() override { speed_ = running_ = 0; }

    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return true; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { return true; }
    bool disableOutputs() override { return true; }
    uint32_t getSpeedInMilliHz() override { return 0; }
    void applySpeedAcceleration() override {}
    int8_t move(int32_t, bool) override { return 0; }
    void forceStopAndNewPosition(int32_t) override {}

private:
    double at_ = 0, target_ = 0, speed_ = 0, hz_ = 0, acceleration_ = 1;
    uint32_t nextHz_ = 0, nextAcceleration_ = 0;
    bool running_ = false, stopping_ = false;
};

Motor motor;
uint32_t now = 0;
bool playing = false;  // not while the mode waits for a stop
int msLeft = 0;
struct TimeIsUp {};
double fastestMmPerS = 0, deepestMm = 0, nearestMm = 0;
}  // namespace

// ------------------------- FreeRTOS, as far as the engine asks something of it

#define portENTER_CRITICAL(mux) (void)(mux)
#define portEXIT_CRITICAL(mux) (void)(mux)
#define portMUX_INITIALIZER_UNLOCKED 0
#define pdMS_TO_TICKS(ms) (ms)
#define portTICK_PERIOD_MS 1
#define portMAX_DELAY 0xffffffffu
#define pdTRUE 1
#define pdPASS 1
#undef ESP_LOGE
#define ESP_LOGE(...) ((void)0)
using portMUX_TYPE = int;
using TickType_t = uint32_t;
using BaseType_t = int;
using UBaseType_t = unsigned;
using TaskFunction_t = void (*)(void *);
using TaskHandle_t = void *;
using SemaphoreHandle_t = void *;

inline SemaphoreHandle_t xSemaphoreCreateMutex() { return &motor; }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t) { return pdTRUE; }
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t) { return pdTRUE; }
inline TickType_t xTaskGetTickCount() { return now; }
inline void vTaskDelay(TickType_t ms) {
    for (; ms > 0; --ms) {
        if (playing && msLeft-- <= 0) throw TimeIsUp{};
        motor.pass();
        fastestMmPerS = std::max(fastestMmPerS, motor.mmPerS());
        deepestMm = std::max(deepestMm, motor.mm());
        nearestMm = std::min(nearestMm, motor.mm());
        ++now;
    }
}
inline void vTaskSuspend(TaskHandle_t) {}
bool woken = false;
inline void xTaskNotifyGive(TaskHandle_t) { woken = true; }
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) {
    while (!woken) vTaskDelay(1);
    woken = false;
    return 1;
}
TaskFunction_t strokingTask = nullptr;
inline BaseType_t xTaskCreatePinnedToCore(TaskFunction_t task, const char *, uint32_t, void *,
                                          UBaseType_t, TaskHandle_t *handle, BaseType_t) {
    strokingTask = task;
    *handle = &motor;
    return pdPASS;
}

#include "../../lib/StrokeEngine/src/StrokeEngine.cpp"

// ------------------------------------------------------------------ the session

namespace {
machineGeometry rail{.physicalTravel = travelMm + 12, .keepoutBoundary = 6};
motorProperties limits{.maxSpeed = maxMmPerS, .maxAcceleration = 50000, .stepsPerMillimeter = stepsPerMm};
constexpr uint64_t revision = 7;

// The settings go to the engine as stroke_engine.cpp hands them over.
class Session {
public:
    explicit Session(Pattern *pattern = new SimpleStroke("Simple Stroke")) {
        engine.bindMotionOwner(revision, [](uint64_t asked) { return asked == revision; });
        engine.begin(&rail, &limits, &motor);
        engine.thisIsHome(5, true);
        engine.setPattern(pattern, false);
        engine.setSensation(0, true);
        depth(60);
        stroke(50);
    }
    void depth(float percent) { engine.setDepth(percent * travelMm / 100, false); }
    void stroke(float percent) { engine.setStroke(percent * travelMm / 100, true); }
    void speed(float percent) {
        if (percent == 0) engine.stopMotionForOwner(revision);
        else if (engine.getState() == READY) start();
        engine.setSpeed(percent, true);
    }
    void start() { TEST_ASSERT_TRUE(engine.startPatternForOwner(revision)); }

    // Returns the fastest the carriage went, in mm/s. Stop'n'Go pauses for up
    // to 5 s before it takes the next move.
    double play(int ms) {
        fastestMmPerS = 0;
        deepestMm = nearestMm = motor.mm();
        msLeft = ms;
        playing = true;
        woken = true;  // the task goes on from the play before
        try {
            strokingTask(&engine);
        } catch (const TimeIsUp &) {}
        playing = false;
        return fastestMmPerS;
    }
    // Plays until this is so, which must be within 5 s.
    void playUntil(const std::function<bool()> &so) {
        for (int ms = 0; !so(); ++ms) {
            TEST_ASSERT_LESS_THAN(5000, ms);
            play(1);
        }
    }

private:
    StrokeEngine engine;
};

const std::vector<std::function<Pattern *()>> patterns{
    [] { return new SimpleStroke("Simple Stroke"); },
    [] { return new TeasingPounding("Teasing Pounding"); },
    [] { return new RoboStroke("Robo Stroke"); },
    [] { return new HalfnHalf("Half'n'Half"); },
    [] { return new Deeper("Deeper"); },
    [] { return new StopNGo("Stop'n'Go"); },
    [] { return new Insist("Insist"); },
};
}  // namespace

void setUp() {
    motor = Motor();
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([] { return now; });
    fakeit::When(Method(ArduinoFake(), map)).AlwaysDo([](long x, long a, long b, long c, long d) {
        return (x - a) * (d - c) / (b - a) + c;
    });
    // Patterns print their settings.
    fakeit::When(OverloadedMethod(ArduinoFake(Serial), print, size_t(const String &))).AlwaysReturn(0);
    fakeit::When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const String &))).AlwaysReturn(0);
    fakeit::When(OverloadedMethod(ArduinoFake(Serial), println, size_t(const char[]))).AlwaysReturn(0);
}
void tearDown() {}

void test_after_a_break_the_new_depth_is_reached_at_the_set_speed() {
    for (const auto &pattern : patterns) {
        for (const float percent : {3.0f, 40.0f}) {
            Session session(pattern());
            session.speed(100);
            session.play(5000);
            session.speed(0);
            session.stroke(0);
            session.depth(90);
            session.speed(percent);
            TEST_ASSERT_DOUBLE_WITHIN(0.1, percent / 100 * maxMmPerS, session.play(12000));
            TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.9 * travelMm, motor.mm());
        }
    }
}

void test_a_new_depth_while_playing_is_reached_at_the_set_speed() {
    for (const auto &pattern : patterns) {
        Session session(pattern());
        session.speed(60);
        session.play(5000);
        session.stroke(0);
        session.play(5000);
        session.speed(5);
        session.play(1000);
        for (const float percent : {90.0f, 20.0f}) {
            session.depth(percent);
            TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.05 * maxMmPerS, session.play(12000));
            TEST_ASSERT_DOUBLE_WITHIN(0.1, percent / 100 * travelMm, motor.mm());
        }
    }
}

void test_a_new_speed_counts_on_the_way() {
    Session session;
    session.stroke(0);
    session.speed(40);
    session.play(100);
    session.play(100);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.4 * maxMmPerS, motor.mmPerS());
    session.speed(5);
    session.play(120);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.05 * maxMmPerS, session.play(100));
    TEST_ASSERT_LESS_THAN_DOUBLE(0.6 * travelMm, motor.mm());
}

// Speed 0 brakes a move with the acceleration it began with.
void test_a_stop_on_the_way_holds_soon() {
    for (const float percent : {1.0f, 3.0f, 10.0f, 20.0f, 40.0f, 100.0f}) {
        Session session;
        // The move before was a slow one.
        session.speed(1);
        session.play(1000);
        session.speed(0);
        session.stroke(0);
        session.depth(100);
        session.speed(percent);
        session.playUntil([&] { return motor.mmPerS() > percent / 100 * maxMmPerS - 0.1; });
        const double from = motor.mm();
        const uint32_t asked = now;
        session.speed(0);
        TEST_ASSERT_LESS_OR_EQUAL(201, now - asked);
        TEST_ASSERT_LESS_OR_EQUAL_DOUBLE(travelMm / 8 + 0.1, motor.mm() - from);
        TEST_ASSERT_EQUAL_DOUBLE(0, session.play(1000));
    }
}

void test_the_way_begins_gently_after_short_strokes() {
    Session session;
    session.stroke(2);
    session.speed(100);
    session.play(2000);
    session.speed(0);
    session.stroke(0);
    session.depth(90);
    session.speed(5);
    session.play(300);
    TEST_ASSERT_DOUBLE_WITHIN(1, 0.05 * maxMmPerS / 0.2, motor.mmPerS2());
}

// The brake of a move stays as hard as it began, or a lower speed would let the
// carriage run past its end.
void test_a_lower_speed_on_the_way_ends_at_the_depth() {
    const double end = 0.9 * travelMm;
    for (const auto &[before, after] : {std::pair(40.0f, 5.0f), std::pair(100.0f, 3.0f)}) {
        for (double left = 1; left < 60; left += 2) {
            Session session;
            session.stroke(0);
            session.depth(10);
            session.speed(before);
            session.play(2000);
            session.depth(90);
            session.playUntil([&] { return motor.mm() >= end - left; });
            session.speed(after);
            session.play(4000);
            TEST_ASSERT_DOUBLE_WITHIN(0.1, end, motor.mm());
            TEST_ASSERT_LESS_THAN_DOUBLE(end + 0.1, deepestMm);
        }
    }
}

// A remote sets its speed again and again, so a new Depth counts on the way.
void test_a_depth_that_turns_round_on_the_way_is_reached() {
    const double far = 0.9 * travelMm, near = 0.2 * travelMm;
    for (const float before : {40.0f, 100.0f}) {
        for (const float after : {before, 5.0f}) {
            for (double at = near + 5; at < far; at += 5) {
                Session session;
                session.stroke(0);
                session.depth(10);
                session.speed(before);
                session.play(2000);
                session.depth(90);
                session.playUntil([&] { return motor.mm() >= at; });
                session.depth(20);
                session.speed(after);
                session.play(5000);
                TEST_ASSERT_DOUBLE_WITHIN(0.1, near, motor.mm());
                TEST_ASSERT_LESS_THAN_DOUBLE(far + 0.1, deepestMm);
                TEST_ASSERT_GREATER_THAN_DOUBLE(near - 0.1, nearestMm);
            }
        }
    }
}

// Deeper takes its first strokes in parts of the stroke. Under half a
// millimetre no whole step is left for one.
void test_a_stroke_too_short_for_its_pattern_goes_at_the_set_speed() {
    Session session(new Deeper("Deeper"));
    session.speed(100);
    session.play(5000);
    session.speed(0);
    session.stroke(0.2);
    session.depth(90);
    session.speed(5);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.05 * maxMmPerS, session.play(6000));
    TEST_ASSERT_DOUBLE_WITHIN(0.5, 0.9 * travelMm, motor.mm());
    TEST_ASSERT_LESS_THAN_DOUBLE(0.9 * travelMm + 0.1, deepestMm);
}

void test_speed_0_moves_nothing() {
    for (const float stroke : {0.0f, 50.0f}) {
        Session session;
        session.speed(100);
        session.play(5000);
        session.speed(0);
        const int before = motor.moves;
        for (const float depth : {90.0f, 10.0f}) {
            session.stroke(stroke);
            session.depth(depth);
            TEST_ASSERT_EQUAL_DOUBLE(0, session.play(1000));
        }
        TEST_ASSERT_EQUAL(before, motor.moves);
    }
}

// A pattern is started just before it is given its speed.
void test_a_pattern_without_a_stroke_waits_for_its_speed() {
    Session session;
    session.stroke(0);
    session.start();
    TEST_ASSERT_EQUAL_DOUBLE(0, session.play(1000));
    TEST_ASSERT_EQUAL(0, motor.moves);
    session.speed(10);
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.1 * maxMmPerS, session.play(5000));
    TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.6 * travelMm, motor.mm());
}

void test_a_stroke_keeps_the_speed_of_its_pattern() {
    Session session;
    session.stroke(0);
    session.speed(40);
    session.play(2000);
    session.stroke(50);
    session.play(5000);
    const double speed = 0.4 * maxMmPerS, stroke = 0.5 * travelMm;
    TEST_ASSERT_DOUBLE_WITHIN(0.1, speed, session.play(5000));
    TEST_ASSERT_DOUBLE_WITHIN(1, 2 * speed * speed / stroke, motor.mmPerS2());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_after_a_break_the_new_depth_is_reached_at_the_set_speed);
    RUN_TEST(test_a_new_depth_while_playing_is_reached_at_the_set_speed);
    RUN_TEST(test_a_new_speed_counts_on_the_way);
    RUN_TEST(test_a_stop_on_the_way_holds_soon);
    RUN_TEST(test_the_way_begins_gently_after_short_strokes);
    RUN_TEST(test_a_lower_speed_on_the_way_ends_at_the_depth);
    RUN_TEST(test_a_depth_that_turns_round_on_the_way_is_reached);
    RUN_TEST(test_a_stroke_too_short_for_its_pattern_goes_at_the_set_speed);
    RUN_TEST(test_speed_0_moves_nothing);
    RUN_TEST(test_a_pattern_without_a_stroke_waits_for_its_speed);
    RUN_TEST(test_a_stroke_keeps_the_speed_of_its_pattern);
    return UNITY_END();
}
