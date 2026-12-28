// How often the feeder of a drawn pattern looks at the motor driver. The controller, the planner and the pulse queue are the
// firmware's own code; the driver, the clock and the time that a turn takes are simulated here, in microseconds.
// `startStreamingTask` sleeps feederSleepMs() after a turn and looks at the Force Limit before it. It used to sleep 1 ms
// and to look at the Force Limit after the turn. Both must play the same steps, and no change may come later than before.
#include <unity.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <deque>
#include <mutex>
#include <random>
#include <thread>
#include <utility>
#include <vector>

namespace sim { inline uint64_t us = 0; }
namespace std { namespace chrono {
struct simulated_clock {
    using duration = microseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = chrono::time_point<simulated_clock>;
    static constexpr bool is_steady = true;
    static time_point now() { return time_point(duration(static_cast<rep>(sim::us))); }
};
} }
#include "../../src/ossm/state/ble.cpp"
// No hand on the speed knob here (services/knobLimit.cpp).
bool knobLimit::handHolds() { return false; }
#include "../../src/ossm/state/settings.cpp"
#include "../../src/services/communication/leased_speed.h"
#define steady_clock simulated_clock
#include "../../src/ossm/streaming/drawn_pattern.cpp"
#undef steady_clock
#include "drive_cap_logic.h"
#include "force_limit_logic.h"

namespace io = streaming::pattern_motor;
using namespace streaming;

namespace {
struct Command { uint16_t ticks; uint8_t steps; bool count_up; };
struct Step {
    uint64_t tick;
    bool up;
    bool operator==(const Step &other) const { return tick == other.tick && up == other.up; }
};

// FastAccelStepper as the pulse queue sees it: ticksInQueue() leaves out the command that runs.
struct Driver {
    std::deque<Command> queue;
    uint64_t clock = 0;     // 16 MHz ticks since the first command started
    uint32_t active = 0;    // left of the command that runs
    int32_t tail = 0;
    bool running = false, ranDry = false;
    std::vector<Step> steps;
    static uint32_t length(const Command &c) { return uint32_t(c.ticks) * std::max(1, int(c.steps)); }
    size_t queueEntries() const { return queue.size(); }
    bool isQueueRunning() const { return running; }
    bool isQueueEmpty() const { return queue.empty(); }
    uint16_t getMaxSpeedInTicks() const { return 80; }
    int32_t getPositionAfterCommandsCompleted() const { return tail; }
    int32_t getCurrentPosition() const { return tail; }
    uint32_t ticksInQueue() const {
        uint32_t all = 0;
        for (size_t i = 1; i < queue.size(); ++i) all += length(queue[i]);
        return all;
    }
    void begin() {
        const auto &c = queue.front();
        active = length(c);
        for (unsigned n = 0; n < c.steps; ++n) steps.push_back({clock + uint64_t(n) * c.ticks, c.count_up});
    }
    void advance(uint32_t us) {
        uint32_t time = us * 16;
        while (running && time >= active) {
            time -= active;
            clock += active;
            queue.pop_front();
            running = !queue.empty();
            if (running) begin();
            else ranDry = true;
        }
        if (running) { active -= time; clock += time; }
    }
    int addQueueEntry(const Command *c, bool start) {
        if (c) {
            if (queue.size() >= 31) return 1;
            queue.push_back(*c);
            tail += c->count_up ? c->steps : -int(c->steps);
        }
        if (start && !running) { running = true; begin(); }
        return 0;
    }
    int moveTimed(int16_t count, uint32_t duration, uint32_t *actual, bool start) {
        const auto n = static_cast<uint8_t>(std::abs(count));
        const Command c{static_cast<uint16_t>(duration / n), n, count > 0};
        *actual = uint32_t(c.ticks) * n;
        return addQueueEntry(&c, start);
    }
};

Driver *driver;
drawn_pattern::PulseQueue *pulses;
io::State motor;
uint64_t revision = 1;
unsigned stops;
uint32_t least;                             // the smallest reserve in the driver, in ticks
constexpr unsigned planUs = 260, writeUs = 60;  // one row on the planner's core, one write to the driver
unsigned planned;

void advance(unsigned us) {
    if (rawPlanner) for (planned += us; planned >= planUs; planned -= planUs)
        if (rawPlanner->prepare([] {}) != frame_plan::RawFramePlanner::Action::Produced) { planned = 0; break; }
    sim::us += us;
    const bool ran = driver->running;
    driver->advance(us);
    io::observedPulseRunning = driver->running;
    if (ran) least = std::min(least, driver->running ? driver->ticksInQueue() + driver->active : 0);
}
}

namespace streaming::pattern_motor {
void setSensation(uint8_t value) { settings.sensation = value; motor.strength = value * .01; }
State read(uint64_t ticket, bool) {
    auto state = motor;
    state.position = driver->tail;
    state.ready = state.ready && ticket == revision;
    state.fullSpeed = 20000;
    state.fraction = state.speed / state.fullSpeed;
    state.stepsPerMm = 20;
    return state;
}
void noteSlowed() {}
void readFiniteState(State &out, bool) { out.position = driver->tail; }
uint32_t now() { return static_cast<uint32_t>(sim::us / 1000); }
bool current(uint64_t ticket) { return ticket == revision; }
bool configureEntry(uint64_t, const State &) { return true; }
FrameResult submit(int32_t target, uint64_t ticket, uint16_t crossing, unsigned followingHolds) {
    advance(writeUs);
    if (!read(ticket).ready) return {Frame::Rejected, "guard"};
    if (pulses->entryState(*driver, target, true) == drawn_pattern::PulseQueue::Entry::Busy) return {Frame::Rejected, "entry_busy"};
    return pulses->submit<Command>(*driver, target, 32000, crossing, 3200, 7, followingHolds, [] { return true; }, false);
}
Park park(uint64_t, int32_t target, bool draining) { return pulses->park(*driver, target, draining); }
void stop(uint64_t) { ++stops; }
}

void setUp() {}
void tearDown() {}

namespace {
struct Drawing { const char *samples; size_t length; uint32_t periodMs; drawn_pattern::SampleFormat format; bool marks; };
const Drawing drawn{"000023287530cb20ffffea60c350dac0ffffcb208ca05dc0753046501b5805dc", 64, 4000, drawn_pattern::SampleFormat::Q16, false};
const Drawing marked{"00081b335a8ee4ffffc4a75d3c3c1603", 32, 2000, drawn_pattern::SampleFormat::Q8, true};

enum class Change { None, Stop, Zero, Speed, Limit, Force };
struct Play {
    const Drawing &drawing = drawn;
    double percent = 10;
    unsigned turnUs = 700;                          // what a turn takes beside its writes
    unsigned lateUs = 0;                            // every wake-up up to this much later
    unsigned stallUs = 0, stallEveryMs = 0;         // no turn at all for this long, again and again
    bool edits = false;                             // a new Speed ten times a second
    Change change = Change::None;                   // one change, this long after the first step
    unsigned changeUs = 0;
    unsigned ms = 20'000;
};
enum class Loop { Before, Now };                    // what the feeder did, and what it does
struct Result { std::vector<Step> steps; double reserveMs, turnsPerSecond; const char *stopped; double waitMs = 0; };

Result play(const Play &plan, Loop loop) {
    Driver d;
    drawn_pattern::PulseQueue queue;
    driver = &d; pulses = &queue;
    sim::us = 5'000'137;
    ++revision;
    stops = planned = 0; least = UINT32_MAX;
    settings = {}; bleState = {}; motor = {};
    motor.ready = true;
    motor.from = -4200; motor.to = -1400;           // 140 mm
    motor.speed = 200 * plan.percent;
    motor.acceleration = 100000;
    motor.strength = .5;
    d.tail = -4200;
    frame_plan::RawFramePlanner::pumpInline = false;
    io::observedPulseRunning = true;
    setDrawnPatternReady(revision, true);
    drawn_pattern::Modifiers marks;
    if (plan.drawing.marks) {
        marks.entries[marks.count++] = {150, 420, 0};
        marks.entries[marks.count++] = {530, 530, 1000};
    }
    TEST_ASSERT_EQUAL_INT(int(PatternStart::Accepted), int(startDrawnPattern(plan.drawing.samples, plan.drawing.length,
        plan.drawing.periodMs, revision, true, plan.drawing.format, marks)));
    std::mt19937 dice(7);
    const uint64_t began = sim::us;
    uint64_t nextStall = began + 1'000'000;
    unsigned turns = 0, edits = 0;
    uint64_t firstStep = 0;
    bool changed = false, yield = false;
    double heldMs = 0, waitMs = 0;                  // what the driver holds at the change, and see waitMs below
    unsigned accepted = 0;
    const auto dueAt = [&] { return firstStep && !changed && plan.change != Change::None ? firstStep + plan.changeUs : UINT64_MAX; };
    // The change comes from another core, at its own time.
    const auto until = [&](uint64_t to) {
        if (const auto due = std::max(dueAt(), sim::us); due < to) {
            advance(static_cast<unsigned>(due - sim::us));
            changed = true;
            heldMs = (d.ticksInQueue() + d.active) / 16000.;
            accepted = acceptedFrames;
            if (plan.change == Change::Stop) requestDrawnPatternStop();
            if (plan.change == Change::Zero) motor.speed = 0;
            if (plan.change == Change::Speed) motor.speed = 200 * (plan.percent > 50 ? 5 : 100);
            if (plan.change == Change::Limit) motor.ceiling = 400;      // a hot motor or a weak supply: 20 mm/s
            if (plan.change == Change::Force) yield = true;
        }
        if (sim::us < to) advance(static_cast<unsigned>(to - sim::us));
    };
    while (sim::us < began + plan.ms * 1000ull) {
        if (plan.edits && sim::us >= began + 2'000'000 + edits * 100'000) motor.speed = 200 * (5 + (++edits * 37) % 60);
        until(sim::us + plan.turnUs / 2);
        const auto load = [&] {
            drawn_hold::Load now;
            now.limited = plan.change == Change::Force;
            now.yield = std::exchange(yield, false);
            loadDrawnPattern(now);
        };
        if (loop == Loop::Now) load();
        bool refillNow;
        uint32_t overUs;
        if (!serviceDrawnPattern(revision, patternServiceMicros(), &refillNow, &overUs)) break;
        if (loop == Loop::Before) load();
        // From the change until the first row that follows it: what the driver held, and the rows prepared before.
        if (changed && rawPlanner && rawPlanner->positivePending()) {
            waitMs = heldMs + (acceptedFrames + rawPlanner->retainedRows() - accepted) * drawn_pattern::pulseFrameMs;
            break;
        }
        until(sim::us + plan.turnUs / 2);
        ++turns;
        if (!firstStep && d.running) firstStep = sim::us;
        if (refillNow) continue;
        // vTaskDelay(n) ends with the n-th tick from now.
        uint64_t wake = (sim::us / 1000 + (loop == Loop::Before ? 1 : drawn_pattern::feederSleepMs(overUs))) * 1000;
        if (plan.lateUs) wake += dice() % plan.lateUs;
        if (plan.stallUs && wake >= nextStall) { wake += plan.stallUs; nextStall = wake + plan.stallEveryMs * 1000; }
        until(wake);
    }
    Result result{d.steps, least / 16000., turns * 1000. / plan.ms, nullptr, waitMs};
    if (stops || d.ranDry || !drawnPatternActive()) result.stopped = drawnPatternStatus().lastStop.reason ? drawnPatternStatus().lastStop.reason : "ran dry";
    cancelDrawnPattern();
    setDrawnPatternReady(revision, false);
    return result;
}

// Neither may stop, and every step of both comes at the same time on the driver's own clock.
std::pair<Result, Result> compare(const Play &plan, const char *what, bool samePath = true) {
    std::pair<Result, Result> both{play(plan, Loop::Before), play(plan, Loop::Now)};
    const auto &[before, now] = both;
    printf("%-34s smallest reserve %5.2f and %5.2f ms, %4.0f and %4.0f turns a second\n", what, before.reserveMs, now.reserveMs,
           before.turnsPerSecond, now.turnsPerSecond);
    TEST_ASSERT_NULL_MESSAGE(before.stopped, what);
    TEST_ASSERT_NULL_MESSAGE(now.stopped, what);
    if (!samePath) return both;
    const size_t n = std::min(before.steps.size(), now.steps.size());
    TEST_ASSERT_GREATER_THAN_UINT(1000, n);
    TEST_ASSERT_TRUE_MESSAGE(std::equal(before.steps.begin(), before.steps.begin() + n, now.steps.begin()), what);
    return both;
}
}

void test_the_same_steps_at_the_same_time_with_fewer_turns() {
    for (const double percent : {10., 25., 50., 100.}) for (const unsigned turnUs : {350u, 700u, 1100u}) {
        char what[60];
        snprintf(what, sizeof what, "Speed %.0f, a turn takes %u us", percent, turnUs);
        const auto [before, now] = compare({drawn, percent, turnUs}, what);
        TEST_ASSERT_TRUE_MESSAGE(now.reserveMs >= 11, what);
        TEST_ASSERT_TRUE_MESSAGE(now.turnsPerSecond < .9 * before.turnsPerSecond, what);
    }
    for (const double percent : {5., 30.}) compare({marked, percent}, "with marks");
}

void test_late_turns_do_not_empty_the_driver() {
    for (const unsigned lateUs : {300u, 1000u, 2000u}) TEST_ASSERT_TRUE(compare({drawn, 10, 700, lateUs}, "late turns").second.reserveMs >= 9);
    // The longest pause of the task that the driver's 16 ms outlast, twenty times a second.
    compare({drawn, 10, 700, 300, 10'000, 40}, "no turn for 10 ms");
}

void test_new_speeds_while_it_plays() {
    // A new Speed starts with the next free row, so the paths may differ by the length of one turn.
    compare({drawn, 10, 700, 300, 0, 0, true}, "a new Speed every 100 ms", false);
    compare({drawn, 10, 700, 300, 6'000, 60, true}, "and no turn for 6 ms", false);
}

// Every turn looks for a change before it hands over a row, and nobody else hands rows over. So however long the feeder sleeps,
// the motor plays nothing more before a Stop than what the driver holds and the rows that are kept in any case.
void test_changes_reach_the_motor_no_later() {
    const std::pair<Change, const char *> changes[] = {{Change::Stop, "a Stop"}, {Change::Zero, "Speed 0"},
                                                       {Change::Speed, "a new Speed"}, {Change::Limit, "a lower limit of the motor"},
                                                       {Change::Force, "the Force Limit"}};
    constexpr double longest = drawn_pattern::queuedDurationMs + drawn_pattern::maxGroupMs +
                               frame_plan::RawFramePlanner::retargetPrefix * drawn_pattern::pulseFrameMs;
    for (const auto &[change, name] : changes) for (const unsigned turnUs : {350u, 700u, 1100u}) {
        double before = 0, now = 0, beforeMost = 0, nowMost = 0;
        unsigned moments = 0;
        for (const double percent : {10., 50., 100.}) for (unsigned n = 0; n < 30; ++n) {
            Play plan{drawn, percent, turnUs, 400};
            plan.change = change;
            plan.changeUs = 900'000 + n * 51'370;
            plan.ms = plan.changeUs / 1000 + 300;
            const double was = play(plan, Loop::Before).waitMs, is = play(plan, Loop::Now).waitMs;
            if (!was || !is) continue;              // on the way in the Force Limit has nothing to do
            ++moments;
            before += was;
            now += is;
            beforeMost = std::max(beforeMost, was);
            nowMost = std::max(nowMost, is);
        }
        TEST_ASSERT_GREATER_THAN_UINT(60, moments);
        char what[80];
        snprintf(what, sizeof what, "%s, a turn takes %u us", name, turnUs);
        printf("%-46s the motor follows after %5.2f and %5.2f ms, at most %5.2f and %5.2f\n", what, before / moments, now / moments,
               beforeMost, nowMost);
        TEST_ASSERT_TRUE_MESSAGE(nowMost <= longest, what);
        TEST_ASSERT_TRUE_MESSAGE(now / moments < before / moments + (change == Change::Force ? -.5 : .25), what);
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_same_steps_at_the_same_time_with_fewer_turns);
    RUN_TEST(test_late_turns_do_not_empty_the_driver);
    RUN_TEST(test_new_speeds_while_it_plays);
    RUN_TEST(test_changes_reach_the_motor_no_later);
    return UNITY_END();
}
