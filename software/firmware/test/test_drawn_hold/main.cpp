#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <random>
#include <string>
#include <vector>

#include "drawn_hold_logic.h"
#include "drawn_modifier_motion.h"
#include "drive_cap_logic.h"
#include "force_limit_logic.h"

void setUp() {}
void tearDown() {}

using namespace drawn_hold;
using drawn_pattern::MarkedPhase;
using drawn_pattern::PhaseLimits;
using drawn_pattern::Waveform;

namespace {

constexpr double stepsPerMm = 20;
constexpr double rowSeconds = 0.002;
constexpr double acceleration = 25000 * stepsPerMm;  // half of the driver's limit
constexpr double fullSpeed = 1000 * stepsPerMm;
const drawn_pattern::MarkerIndex noMarkers{};

std::string hexOf(const std::vector<int> &points) {
    std::string hex;
    char two[3];
    for (const int point : points) {
        std::snprintf(two, sizeof(two), "%02x", point);
        hex += two;
    }
    return hex;
}

// Out in five sixteenths of the cycle, a rest at the top, slowly back.
const std::vector<int> simple{0, 30, 100, 180, 240, 255, 255, 230, 190, 150, 110, 75, 45, 20, 5, 0};
// Two tops with a dip to 160 between them.
const std::vector<int> twoTops{0, 60, 140, 200, 230, 200, 170, 160, 175, 210, 240, 255, 200, 120, 50, 10};

// One drawing in one window at one speed, planned row by row as the firmware
// does: a decision is made at the last row the motor took, the new plan
// starts behind `kept` rows that are ready, and the pulses reach the motor
// seven rows later still.
struct Play {
    Waveform curve;
    Machine machine;
    PhaseLimits limits{};
    std::vector<int32_t> commanded;  // what each row asked for, extension in steps
    std::vector<double> heights, drawings, phases;
    std::vector<Mode> modes;

    struct Row {
        MarkedPhase phase;
        Part part;
        double height = 0, drawing = 0;
    };
    Row accepted;
    Plan plan;
    uint32_t count = 0;
    Watch watch;
    bool zero = false;
    static constexpr int kept = 4;

    Play(const std::vector<int> &points, double windowMm, double fraction, uint32_t periodMs = 2000) {
        const auto hex = hexOf(points);
        TEST_ASSERT_TRUE(curve.decode(hex.data(), hex.size(), periodMs));
        machine.span = windowMm * stepsPerMm;
        machine.stepsPerMm = stepsPerMm;
        machine.acceleration = acceleration;
        setSpeed(fraction);
        accepted.phase.clock.setGoal(limits.rate, 1e9, 1e12);
        accepted.phase.clock.advance(1);
    }
    void setSpeed(double fraction) {
        zero = fraction == 0;
        if (zero) return;
        const auto pace = curve.pace(machine.span, fullSpeed, acceleration, fraction, 2);
        limits = {pace.rate, pace.phaseAcceleration, pace.phaseJerk};
        machine.peak = pace.peak;
        machine.peakOut = pace.peakOut;
    }
    Row next(const Row &from) const {
        Row row = from;
        Part part = from.part.plan() == plan.number ? from.part : plan.start();
        const double before = from.phase.phase;
        if (zero) row.phase.brakeForUser(rowSeconds, limits);
        else row.phase.advance(rowSeconds, limits, noMarkers, 0);
        plan.advance(part, drawn_pattern::cyclesBetween(before, row.phase.phase), rowSeconds);
        row.part = part;
        row.drawing = machine.span * curve.position(row.phase.phase);
        row.height = plan.height(part, row.drawing);
        return row;
    }
    Start start(const Row &row) const {
        Start at;
        at.phase = row.phase.phase;
        at.drawing = machine.span * curve.position(at.phase);
        at.drawingSpeed = machine.span * curve.phaseDerivative(at.phase, 1) * row.phase.clock.rate();
        at.height = plan.height(row.part, at.drawing);
        at.speed = plan.speed(row.part, at.drawingSpeed);
        return at;
    }
    double turnWithin(double horizon) const {
        if (zero) return horizon;
        MarkedPhase ahead = accepted.phase;
        return drawn_pattern::secondsUntil(ahead, curve.wayOut(ahead.phase).turn, limits, noMarkers, 0, nullptr,
                                           horizon);
    }
    Moment moment() const {
        const auto way = curve.wayOut(accepted.phase.phase);
        const auto at = start(accepted);
        Moment now;
        now.mode = accepted.part.mode();
        now.zero = zero;
        now.out = way.out;
        now.waySeconds = zero ? 0 : (way.since + way.turn) / limits.rate;
        now.drawing = at.drawing;
        now.height = at.height;
        now.speed = at.speed;
        now.held = plan.held;
        return now;
    }

    // Rows that are ready when a plan changes, still of the plan before it.
    std::deque<Row> ready;

    void take() {
        Row row;
        if (!ready.empty()) {
            row = ready.front();
            ready.pop_front();
        } else {
            row = next(accepted);
        }
        accepted = row;
        heights.push_back(row.height);
        drawings.push_back(row.drawing);
        phases.push_back(row.phase.phase);
        modes.push_back(row.part.mode());
        commanded.push_back(static_cast<int32_t>(std::lround(std::max(0., std::min(machine.span, row.height)))));
    }
    // What the motor reports, looked at once. True when the plan changed.
    bool look(const Load &load) {
        if (!ready.empty() || accepted.part.plan() != plan.number) return false;
        const auto choice = watch.choose(moment(), load, machine, [&](double horizon) { return turnWithin(horizon); });
        if (!choice) return false;
        Row boundary = accepted;
        for (int i = 0; i < kept; ++i) {
            boundary = next(boundary);
            ready.push_back(boundary);
        }
        Plan changed;
        if (!planFor(changed, count + 1, choice, start(boundary), boundary.part.mode() == Mode::Held, plan.held, curve,
                     machine)) {
            ready.clear();
            return false;
        }
        ++count;
        plan = changed;
        return true;
    }
};

// A carriage on its belt behind that command, something in its way, and the
// servo's encoder read every 23 ms, 14 ms late.
struct Rig {
    Play play;
    drive_cap::Controller controller;
    double carriage = 0;           // mm of extension
    double obstacle = 1e9;         // mm; it gives way under the carriage by `soft` mm/s
    double soft = 0;
    bool limited = true;
    // False: no cap in the motor. The current passes the ceiling with the
    // command this far past the obstacle, and nothing else is known.
    bool inMotor = true;
    double pressMm = 3;
    std::vector<double> carriages;
    std::deque<int32_t> queued;    // what the motor has not run yet
    std::deque<double> history;
    uint32_t now = 1000, sequence = 0, nextReadingAt = 1000, readingAt = 0;
    double reading = 0, measured = NAN, gain = NAN;
    uint32_t yields = 0, changes = 0;
    drive_cap::Controller::Output last;

    explicit Rig(Play p) : play(std::move(p)) {}

    void row() {
        play.take();
        queued.push_back(play.commanded.back());
        if (queued.size() <= 7) return;
        const double command = queued.front() / stepsPerMm;
        queued.pop_front();
        now += 2;
        const double free = carriage + (command - carriage) * (2.0 / 17.0);
        if (free > obstacle) obstacle = std::min(free, obstacle + soft * .002);
        carriage = std::min(free, std::max(obstacle, std::min(carriage, free)));
        if (carriage > obstacle) carriage = obstacle;
        carriages.push_back(carriage);
        history.push_back(carriage);
        if (history.size() > 8) history.pop_front();
        if (now >= nextReadingAt) {
            nextReadingAt = now + 23;
            ++sequence;
            reading = history.front();
            readingAt = now;
        }
        drive_cap::Controller::Input in;
        in.nowMs = now;
        in.counterValid = true;
        in.commandedMm = static_cast<float>(command);
        in.extending = command > lastCommand + 1e-6;
        in.sampleValid = sequence > 0;
        in.sequence = sequence;
        in.sampledAtMs = readingAt;
        in.sampleAgeMs = 14;
        in.measuredMm = static_cast<float>(reading);
        in.volts = 24;
        in.limitShare = limited ? force_limit::shareOfPercent(force_limit::warmUpPercent) : NAN;
        in.original = 560;
        lastCommand = command;
        last = controller.tick(in);
        Load load;
        load.limited = limited;
        if (inMotor) {
            load.yield = load.waits = last.holdYield;
            load.carriage.known = limited && sequence > 0;
            load.carriage.pressing = last.pressing;
            load.carriage.steps = static_cast<float>(reading * stepsPerMm);
            load.carriage.sequence = last.sequence;
            load.carriage.lagSteps = static_cast<float>(last.lagMm * stepsPerMm);
            load.carriage.stepsPerSecond = static_cast<float>(last.measuredMmS * stepsPerMm);
            load.carriage.gainStepsPerSecond2 = static_cast<float>(last.gainMmS2 * stepsPerMm);
        } else {
            load.yield = limited && in.extending && command > obstacle + pressMm;
        }
        if (load.yield) ++yields;
        if (load.yield || sequence != looked || now - lookedAt >= 25) {
            looked = sequence;
            lookedAt = now;
            if (play.look(load)) ++changes;
        }
    }
    void run(double seconds) {
        for (int i = 0; i < seconds / rowSeconds; ++i) row();
    }

  private:
    double lastCommand = 0;
    uint32_t looked = 0, lookedAt = 0;
};

// Positions 2 ms apart: no jump, and no more acceleration than `most` steps/s2.
void checkSmooth(const std::vector<double> &heights, double span, double most, const char *what) {
    char text[120];
    for (size_t i = 2; i < heights.size(); ++i) {
        const double bend = std::abs(heights[i] - 2 * heights[i - 1] + heights[i - 2]) / (rowSeconds * rowSeconds);
        std::snprintf(text, sizeof(text), "%s: row %zu, %.0f mm/s2", what, i, bend / stepsPerMm);
        TEST_ASSERT_TRUE_MESSAGE(bend <= most, text);
        std::snprintf(text, sizeof(text), "%s: row %zu, %.2f of %.0f steps", what, i, heights[i], span);
        TEST_ASSERT_TRUE_MESSAGE(heights[i] >= -.5 && heights[i] <= span + .5, text);
    }
}

void test_a_glide_starts_at_the_commands_speed_and_ends_at_rest() {
    const Pace pace{4000, 2500, .4 * acceleration};
    for (double from : {-900., -40., 0., 3., 250., 1800.})
        for (double speed : {-3000., 0., 200., 6000.}) {
            const Glide lead = glide(from, speed, .04, pace);
            TEST_ASSERT_DOUBLE_WITHIN(1e-9, from, lead.height(0));
            TEST_ASSERT_DOUBLE_WITHIN(1e-6, speed, lead.speedAt(0));
            TEST_ASSERT_TRUE(lead.over(lead.seconds));
            TEST_ASSERT_EQUAL_DOUBLE(0, lead.height(lead.seconds));
            TEST_ASSERT_DOUBLE_WITHIN(.01, 0, lead.height(lead.seconds * .9999f));
            double furthest = 0;
            constexpr int parts = 400;
            const double dt = double(lead.seconds) / parts;
            for (int i = 0; i <= parts; ++i) {
                const auto at = [&](double k) { return lead.height(static_cast<float>(k * dt)); };
                furthest = std::max(furthest, at(i));
                if (i < 1 || i >= parts - 1) continue;
                TEST_ASSERT_DOUBLE_WITHIN(2 + std::abs(speed) * .01 + std::abs(from) * .05,
                                          (at(i + 1) - at(i - 1)) / (2 * dt), lead.speedAt(static_cast<float>(i * dt)));
                TEST_ASSERT_TRUE(std::abs(at(i + 1) - 2 * at(i) + at(i - 1)) / (dt * dt) <= .41 * acceleration);
            }
            TEST_ASSERT_DOUBLE_WITHIN(.5, furthest, lead.furthest());
        }
}

void test_a_drawing_that_is_not_held_has_an_empty_part() {
    const Plan plan;
    const Part part = plan.start();
    const Part empty{};
    TEST_ASSERT_EQUAL_MEMORY(&empty, &part, sizeof(part));
    Part moved = part;
    plan.advance(moved, .001, .002);
    TEST_ASSERT_EQUAL_MEMORY(&empty, &moved, sizeof(moved));
    TEST_ASSERT_EQUAL_DOUBLE(123, plan.height(part, 123));
}

// Rows until the drawing is on its way out and above `share` of the window.
void playTo(Play &play, double share) {
    do play.take();
    while (!(play.curve.wayOut(play.phases.back()).out && play.drawings.back() > share * play.machine.span));
}

void test_the_command_waits_for_the_turn_and_comes_back_with_the_drawing() {
    Play play(simple, 100, .2);
    playTo(play, .4);
    const auto at = play.start(play.accepted);
    Plan plan;
    TEST_ASSERT_TRUE(wait(plan, 1, at, at.height, .04, play.curve, play.machine));
    TEST_ASSERT_TRUE(plan.mode == Mode::Held);
    play.plan = plan;
    const size_t from = play.heights.size();
    const auto way = play.curve.wayOut(at.phase);
    size_t turned = 0, met = 0;
    for (int i = 0; i < 3000 && !met; ++i) {
        play.take();
        if (!turned && play.modes.back() == Mode::Rejoin) turned = play.heights.size() - 1;
        if (turned && play.modes.back() == Mode::Drawing) met = play.heights.size() - 1;
    }
    TEST_ASSERT_TRUE(turned && met);
    // It waits where it stopped while the drawing goes on out and rests...
    for (size_t i = from + 100; i < turned; ++i) TEST_ASSERT_DOUBLE_WITHIN(1e-6, plan.held, play.heights[i]);
    TEST_ASSERT_DOUBLE_WITHIN(.002, 0, drawn_pattern::cyclesBetween(at.phase + way.turn, play.phases[turned]));
    // ...comes back with it, all the way with less to go...
    for (size_t i = turned; i < met; ++i) {
        TEST_ASSERT_TRUE(play.heights[i] <= play.drawings[i] + 1e-6);
        TEST_ASSERT_DOUBLE_WITHIN(1e-6, play.drawings[i] / play.machine.span, play.heights[i] / plan.held);
    }
    // ...and they meet where the drawing rests, at that very moment.
    TEST_ASSERT_DOUBLE_WITHIN(.5, 0, play.heights[met]);
    TEST_ASSERT_DOUBLE_WITHIN(.002, 15 / 16., play.phases[met]);
    for (int i = 0; i < 600; ++i) play.take();
    for (size_t i = met; i < play.heights.size(); ++i) TEST_ASSERT_EQUAL_DOUBLE(play.drawings[i], play.heights[i]);
}

void test_a_dip_that_stays_further_out_does_not_move_the_carriage() {
    Play play(twoTops, 100, .1);
    playTo(play, .45);
    const auto at = play.start(play.accepted);
    Plan plan;
    TEST_ASSERT_TRUE(wait(plan, 1, at, at.height, .04, play.curve, play.machine));
    play.plan = plan;
    size_t turned = 0;
    bool dipped = false;
    for (int i = 0; i < 6000 && !turned; ++i) {
        play.take();
        dipped = dipped || !play.curve.wayOut(play.phases.back()).out;
        if (play.modes.back() == Mode::Rejoin) turned = play.heights.size() - 1;
        else if (i > 200) TEST_ASSERT_DOUBLE_WITHIN(1e-6, plan.held, play.heights.back());
    }
    TEST_ASSERT_TRUE(dipped);
    // The way back starts at the second top, not at the first.
    TEST_ASSERT_DOUBLE_WITHIN(1, play.machine.span, play.drawings[turned]);

    // Held above the dip, the carriage comes back into it with the drawing.
    Play higher(twoTops, 100, .1);
    playTo(higher, .75);
    const auto there = higher.start(higher.accepted);
    TEST_ASSERT_TRUE(wait(plan, 1, there, there.height, .04, higher.curve, higher.machine));
    TEST_ASSERT_DOUBLE_WITHIN(1, 160 / 255. * higher.machine.span, plan.meet);
    TEST_ASSERT_DOUBLE_WITHIN(1e-3, (plan.held - plan.meet) / (230 / 255. * higher.machine.span - plan.meet), plan.scale);
}

void test_a_hold_that_is_seen_after_the_turn_shortens_the_rest_of_the_way() {
    Play play(simple, 100, .2);
    playTo(play, .9);
    while (play.curve.wayOut(play.phases.back()).out) play.take();
    for (int i = 0; i < 40; ++i) play.take();
    const auto at = play.start(play.accepted);
    TEST_ASSERT_TRUE(at.drawingSpeed < 0);
    const double held = at.height - 5 * stepsPerMm;
    Plan plan;
    TEST_ASSERT_TRUE(wait(plan, 1, at, held, .08, play.curve, play.machine));
    TEST_ASSERT_TRUE(plan.mode == Mode::Rejoin);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, held / at.drawing, plan.scale);
    play.plan = plan;
    play.heights.clear();
    play.drawings.clear();
    play.heights.push_back(at.height);
    for (int i = 0; i < 600; ++i) play.take();
    checkSmooth(play.heights, play.machine.span, acceleration, "late hold");
}

void test_the_command_stops_in_forty_milliseconds_and_never_past_the_top() {
    for (double share : {.2, .5, .8, .97, .999}) {
        Play play(simple, 120, .5);
        playTo(play, share);
        const auto at = play.start(play.accepted);
        Plan plan;
        TEST_ASSERT_TRUE(brake(plan, 1, at, play.curve, play.machine));
        play.plan = plan;
        const size_t from = play.heights.size() - 2;
        for (int i = 0; i < 21; ++i) {
            play.take();
            TEST_ASSERT_TRUE(play.heights.back() <= play.machine.span + 1e-6);
        }
        if (plan.mode == Mode::Held) {
            TEST_ASSERT_DOUBLE_WITHIN(1e-6, plan.held, play.heights.back());
            TEST_ASSERT_TRUE(plan.held - at.height <= std::max(0., at.speed) * .02 + 1e-6);
        }
        checkSmooth({play.heights.begin() + from, play.heights.end()}, play.machine.span, 1.05 * acceleration, "brake");
    }
}

// Held at 30 of 100 mm, and nothing is in the way any more while the drawing
// is at `share`. No cap in the motor says where the carriage is.
void releaseAt(Play &play, double share) {
    playTo(play, .3);
    Plan plan;
    TEST_ASSERT_TRUE(wait(plan, 1, play.start(play.accepted), .3 * play.machine.span, .04, play.curve, play.machine));
    play.plan = plan;
    play.count = 1;
    playTo(play, share);
    TEST_ASSERT_TRUE(play.modes.back() == Mode::Held);
}

void test_a_command_on_its_way_out_again_stops_for_the_turn_and_for_speed_zero() {
    const Load off;  // the limit was switched off
    for (const bool zero : {false, true}) {
        Play play(simple, 100, .15);
        releaseAt(play, .85);
        const double top = play.machine.peakOut;
        double furthest = 0;
        size_t since = 0;
        for (int i = 0; i < 1500; ++i) {
            play.take();
            if (i % 12 == 0) play.look(off);
            if (zero && i == 60) play.setSpeed(0);
            const double before = play.heights[play.heights.size() - 2], now = play.heights.back();
            TEST_ASSERT_TRUE((now - before) / rowSeconds <= top * 1.0001);
            if (zero ? !play.zero : play.curve.wayOut(play.phases.back()).out) {
                furthest = now;
                since = play.heights.size();
            } else {
                // One look, the rows that are ready, and 40 ms to come to rest.
                TEST_ASSERT_TRUE(now <= furthest + top * (zero ? .054 : .01) + 1);
            }
            if (since && play.heights.size() > since + 60 && zero) TEST_ASSERT_DOUBLE_WITHIN(1e-6, before, now);
        }
        TEST_ASSERT_TRUE(since > 0);
        // It had set out.
        TEST_ASSERT_TRUE(furthest > .32 * play.machine.span && furthest < .95 * play.machine.span);
        checkSmooth(play.heights, play.machine.span, acceleration, zero ? "zero" : "turn");
    }
}

void test_a_command_that_comes_back_is_at_rest_before_it_goes_out_again() {
    Play play(simple, 100, .2);
    playTo(play, .6);
    auto at = play.start(play.accepted);
    Plan plan;
    const Choice out{Step::Out, at.drawing, .04};
    at.speed = -1;
    TEST_ASSERT_FALSE(planFor(plan, 1, out, at, true, .5 * at.drawing, play.curve, play.machine));
    at.speed = 0;
    at.height = .5 * at.drawing;
    TEST_ASSERT_TRUE(planFor(plan, 1, out, at, true, .5 * at.drawing, play.curve, play.machine));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, at.drawing, plan.held);
    // Not where it waits already, and not once the drawing has turned.
    TEST_ASSERT_FALSE(planFor(plan, 1, out, at, true, at.drawing - .5, play.curve, play.machine));
    TEST_ASSERT_FALSE(planFor(plan, 1, out, at, false, .5 * at.drawing, play.curve, play.machine));
    // Never past the drawing.
    TEST_ASSERT_TRUE(planFor(plan, 1, {Step::Out, 1e9, .04}, at, true, .5 * at.drawing, play.curve, play.machine));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, at.drawing, plan.held);
}

void test_a_place_the_drawing_never_goes_below_is_not_waited_at() {
    // This drawing stays in the outer half.
    Play play({128, 150, 200, 240, 255, 240, 200, 160, 128, 128, 128, 128, 128, 128, 128, 128}, 100, .2);
    playTo(play, .7);
    const auto at = play.start(play.accepted);
    Plan plan;
    TEST_ASSERT_TRUE(wait(plan, 1, at, 0, .04, play.curve, play.machine));
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 128 / 255. * play.machine.span + 1, plan.held);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 128 / 255. * play.machine.span, plan.meet);

    // One that stands still all the time has no way back at all.
    Play flat(std::vector<int>(16, 90), 100, .2);
    TEST_ASSERT_FALSE(wait(plan, 1, flat.start(flat.accepted), 400, .04, flat.curve, flat.machine));
}

// --- what the watch decides ---------------------------------------------------

held_stroke::Carriage carriageAt(double mm, bool pressing, float mmPerSecond = 0) {
    static uint32_t sequence = 0;
    held_stroke::Carriage carriage;
    carriage.known = true;
    carriage.pressing = pressing;
    carriage.steps = static_cast<float>(mm * stepsPerMm);
    carriage.sequence = ++sequence;
    carriage.lagSteps = 60;
    carriage.stepsPerSecond = mmPerSecond * static_cast<float>(stepsPerMm);
    carriage.gainStepsPerSecond2 = 0;
    return carriage;
}
const Machine machine{100 * stepsPerMm, stepsPerMm, 150 * stepsPerMm, 150 * stepsPerMm, acceleration};
double later(double horizon) { return horizon; }
double soon(double) { return .03; }

Moment movingOut(double mm, double mmPerSecond) {
    Moment now;
    now.out = true;
    now.waySeconds = 1;
    now.drawing = now.height = mm * stepsPerMm;
    now.speed = mmPerSecond * stepsPerMm;
    return now;
}

void test_a_held_carriage_stops_the_command_and_a_passed_ceiling_goes_back() {
    Load load;
    load.limited = load.yield = load.waits = true;
    load.carriage = carriageAt(30, true);
    Watch watch;
    TEST_ASSERT_TRUE(watch.choose(movingOut(34, 100), load, machine, later).step == Step::Brake);
    // The drawing is about to turn: straight to the carriage.
    auto choice = watch.choose(movingOut(34, 100), load, machine, soon);
    TEST_ASSERT_TRUE(choice.step == Step::Wait);
    TEST_ASSERT_DOUBLE_WITHIN(1.01, 30.25 * stepsPerMm, choice.held);
    // No cap in the motor (the current passed the ceiling): 54 ms back.
    load.waits = false;
    load.carriage = {};
    choice = watch.choose(movingOut(34, 100), load, machine, later);
    TEST_ASSERT_TRUE(choice.step == Step::Wait);
    TEST_ASSERT_DOUBLE_WITHIN(1, (34 - 5.4) * stepsPerMm, choice.held);
}

void test_a_free_carriage_changes_nothing() {
    Load load;
    load.limited = true;
    Watch watch;
    load.carriage = carriageAt(32, false, 100);
    load.carriage.lagSteps = 34;
    TEST_ASSERT_FALSE(bool(watch.choose(movingOut(34, 100), load, machine, soon)));
    load.carriage = {};
    TEST_ASSERT_FALSE(bool(watch.choose(movingOut(34, 100), load, machine, soon)));
    // Pressed with a little lead, long before the turn: the hold is yet to come.
    load.carriage = carriageAt(32, true);
    TEST_ASSERT_FALSE(bool(watch.choose(movingOut(34, 100), load, machine, later)));
    // Shortly before the turn, or at Speed zero, the lead comes out.
    load.carriage = carriageAt(32, true);
    TEST_ASSERT_TRUE(watch.choose(movingOut(34, 100), load, machine, soon).step == Step::Wait);
    auto stopping = movingOut(34, 100);
    stopping.zero = true;
    load.carriage = carriageAt(32, true);
    TEST_ASSERT_TRUE(watch.choose(stopping, load, machine, later).step == Step::Wait);
}

void test_a_carriage_that_is_only_slowed_gets_its_lead_out_before_the_turn() {
    Load load;
    load.limited = true;
    Watch watch;
    for (int reading = 0; reading < 3; ++reading) {
        load.carriage = carriageAt(24 + reading, false, 30);
        load.carriage.lagSteps = 9 * 20;
        const auto choice = watch.choose(movingOut(34, 100), load, machine, soon);
        TEST_ASSERT_EQUAL(reading > 0, bool(choice));
        if (choice) TEST_ASSERT_TRUE(choice.held > load.carriage.steps && choice.held < 34 * stepsPerMm);
    }
}

void test_a_waiting_command_follows_a_carriage_that_gives_way() {
    Load load;
    load.limited = true;
    Watch watch;
    Moment now = movingOut(60, 0);
    now.mode = Mode::Held;
    now.height = now.held = 34 * stepsPerMm;
    load.carriage = carriageAt(31, true);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, later)));
    load.carriage = carriageAt(33, true);
    auto choice = watch.choose(now, load, machine, later);
    TEST_ASSERT_TRUE(choice.step == Step::Out);
    TEST_ASSERT_DOUBLE_WITHIN(1.01, 35.5 * stepsPerMm, choice.held);
    // Free: the same lead ahead of where the carriage will be.
    load.carriage = carriageAt(33.5, false, 50);
    choice = watch.choose(now, load, machine, later);
    TEST_ASSERT_TRUE(choice.step == Step::Out);
    TEST_ASSERT_DOUBLE_WITHIN(1.01, (36 + 50 * .062) * stepsPerMm, choice.held);
    // No limit any more: to the drawing.
    load.limited = false;
    load.carriage = {};
    choice = watch.choose(now, load, machine, later);
    TEST_ASSERT_TRUE(choice.step == Step::Out);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, now.drawing, choice.held);
}

void test_a_command_that_ran_on_comes_back_to_a_short_lead() {
    Load load;
    load.limited = true;
    Watch watch;
    Moment now = movingOut(80, 0);
    now.mode = Mode::Held;
    now.height = now.held = 46 * stepsPerMm;
    load.carriage = carriageAt(31, true);
    const auto choice = watch.choose(now, load, machine, later);
    TEST_ASSERT_TRUE(choice.step == Step::Wait);
    TEST_ASSERT_DOUBLE_WITHIN(1.01, 33.5 * stepsPerMm, choice.held);
    // Once: a small move of the carriage is not followed back.
    now.height = now.held = choice.held;
    load.carriage = carriageAt(30.7, true);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, later)));
    // A carriage that is free is on its way to the command.
    now.height = now.held = 46 * stepsPerMm;
    load.carriage = carriageAt(31, false);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, later)));
}

void test_the_lead_comes_out_before_the_turn_and_stays_out() {
    Load load;
    load.limited = true;
    Watch watch;
    Moment now = movingOut(60, 0);
    now.mode = Mode::Held;
    now.height = now.held = 34 * stepsPerMm;
    load.carriage = carriageAt(31, true);
    auto choice = watch.choose(now, load, machine, [](double) { return .15; });
    TEST_ASSERT_TRUE(choice.step == Step::Wait);
    TEST_ASSERT_DOUBLE_WITHIN(1.01, 31.25 * stepsPerMm, choice.held);
    now.height = now.held = choice.held;
    // Aimed again only for more than half a millimetre, and only inwards.
    load.carriage = carriageAt(30.7, true);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, [](double) { return .12; })));
    load.carriage = carriageAt(31.6, true);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, [](double) { return .10; })));
    // The turn is a little later than it looked: no new push for that.
    load.carriage = carriageAt(31, true);
    TEST_ASSERT_FALSE(bool(watch.choose(now, load, machine, [](double) { return .3; })));
    // The drawing pauses before its turn: there is time to press again.
    TEST_ASSERT_TRUE(watch.choose(now, load, machine, [](double horizon) { return horizon; }).step == Step::Out);
}

// --- all of it with a carriage -------------------------------------------------

void test_a_free_carriage_plays_the_drawing_as_it_is() {
    for (double fraction : {.05, .3, 1.}) {
        Rig rig(Play(simple, 120, fraction));
        rig.run(12);
        TEST_ASSERT_EQUAL_UINT32(0, rig.changes);
        for (size_t i = 0; i < rig.play.heights.size(); ++i)
            TEST_ASSERT_EQUAL_DOUBLE(rig.play.drawings[i], rig.play.heights[i]);
    }
}

void test_a_drawing_plays_on_against_a_wall_and_keeps_its_time() {
    for (double fraction : {.05, .15, .4}) {
        Play free(simple, 120, fraction);
        Rig rig(Play(simple, 120, fraction));
        rig.obstacle = 50;
        rig.run(20);
        TEST_ASSERT_TRUE(rig.changes > 0);
        const auto &play = rig.play;
        double furthest = 0;
        unsigned rows = 0, held = 0;
        for (size_t i = 0; i < play.heights.size(); ++i) {
            free.take();
            // The clock is the same as without the wall.
            TEST_ASSERT_EQUAL_DOUBLE(free.phases[i], play.phases[i]);
            furthest = std::max(furthest, play.heights[i] / stepsPerMm);
            ++rows;
            held += play.modes[i] == Mode::Held;
        }
        // The command runs into the wall by what it takes to notice it.
        char text[80];
        std::snprintf(text, sizeof(text), "speed %.0f %%: %.1f mm past the wall", fraction * 100, furthest - 50);
        const double speed = play.machine.peak / stepsPerMm;
        TEST_ASSERT_TRUE_MESSAGE(furthest - 50 < 4 + .14 * speed, text);
        TEST_ASSERT_TRUE(held > rows / 10 && held < rows * 9 / 10);
        checkSmooth(play.heights, play.machine.span, 1.6 * acceleration, "wall");
        // Whenever the drawing is at its lowest, the command is there too.
        for (size_t i = 0; i < play.heights.size(); ++i)
            if (play.drawings[i] < .5) TEST_ASSERT_DOUBLE_WITHIN(1, play.drawings[i], play.heights[i]);
    }
}

void test_a_waiting_command_stays_close_to_the_carriage() {
    // The lead is how far the carriage jumps when the wall is gone at once.
    for (double fraction : {.05, .15, .4}) {
        Rig rig(Play(simple, 120, fraction));
        rig.obstacle = 50;
        rig.run(20);
        unsigned waited = 0, checked = 0;
        for (size_t i = 0; i < rig.play.modes.size(); ++i) {
            waited = rig.play.modes[i] == Mode::Held ? waited + 1 : 0;
            if (waited * rowSeconds < .25) continue;
            ++checked;
            TEST_ASSERT_TRUE(rig.play.heights[i] < (50 + 3.1) * stepsPerMm);
        }
        TEST_ASSERT_TRUE(checked > 100);
    }
}

void test_the_way_back_starts_at_the_carriage_not_ahead_of_it() {
    Rig rig(Play(simple, 120, .15));
    rig.obstacle = 50;
    rig.run(20);
    const auto &play = rig.play;
    unsigned turns = 0;
    for (size_t i = 1; i < play.modes.size(); ++i)
        if (play.modes[i] == Mode::Rejoin && play.modes[i - 1] == Mode::Held) {
            ++turns;
            TEST_ASSERT_DOUBLE_WITHIN(.35 * stepsPerMm, 50.25 * stepsPerMm, play.heights[i]);
        }
    TEST_ASSERT_TRUE(turns >= 3);
}

void test_something_soft_is_followed_and_never_faster_than_the_drawing() {
    Rig rig(Play(simple, 120, .1));
    rig.obstacle = 40;
    rig.soft = 15;
    rig.run(4);
    double furthest = 0;
    for (const double height : rig.play.heights) furthest = std::max(furthest, height / stepsPerMm);
    // It went on out with the carriage.
    TEST_ASSERT_TRUE(rig.obstacle > 45);
    TEST_ASSERT_TRUE(furthest > 46);
    for (size_t i = 0; i < rig.play.heights.size(); ++i)
        if (rig.play.modes[i] == Mode::Held)
            TEST_ASSERT_TRUE(rig.play.heights[i] <= rig.play.machine.span + 1e-6);
}

void test_without_the_wall_the_command_is_the_drawing_again_within_a_cycle() {
    for (const double gone : {.35, .6, .9, 1.3, 1.9, 2.4}) {
        Rig rig(Play(simple, 120, .15));
        rig.obstacle = 50;
        const double cycle = 1 / rig.play.limits.rate;
        rig.run(gone * cycle);
        rig.obstacle = 1e9;
        rig.run(1.2 * cycle);
        const size_t from = rig.play.heights.size();
        rig.run(2 * cycle);
        for (size_t i = from; i < rig.play.heights.size(); ++i)
            TEST_ASSERT_EQUAL_DOUBLE(rig.play.drawings[i], rig.play.heights[i]);
        checkSmooth(rig.play.heights, rig.play.machine.span, 1.6 * acceleration, "gone");
    }
}

// Whatever is in the way, whenever it goes or the limit is switched off, with
// a cap in the motor or without one: from its first row to its last the
// command goes out no faster than the drawing does by itself, and not at all
// while the drawing comes back.
void test_the_command_never_goes_out_faster_than_the_drawing_or_against_it() {
    const std::vector<int> slowOut{0, 10, 25, 45, 65, 85, 105, 125, 145, 165, 185, 205, 225, 245, 255, 120};
    const std::vector<int> straight{0, 32, 64, 96, 128, 160, 192, 224, 255, 224, 192, 160, 128, 96, 64, 32};
    const std::vector<int> pauses{0, 50, 100, 100, 100, 150, 180, 180, 180, 255, 255, 180, 120, 60, 20, 0};
    std::mt19937 random(2894);
    const auto between = [&](double low, double high) {
        return std::uniform_real_distribution<double>(low, high)(random);
    };
    unsigned waited = 0, setOut = 0;
    for (const auto &points : {simple, twoTops, slowOut, straight, pauses})
        for (const double fraction : {.03, .1, .25, .6, 1.})
            for (int round = 0; round < 16; ++round) {
                const double window = between(50, 160);
                Play free(points, window, fraction);
                const double cycle = 1 / free.limits.rate;
                double fastest = 0;
                for (int i = 0; i < 2 * cycle / rowSeconds; ++i) {
                    free.take();
                    if (i) fastest = std::max(fastest, free.heights[i] - free.heights[i - 1]);
                }
                Rig rig(Play(points, window, fraction));
                rig.inMotor = round % 2;
                rig.pressMm = between(1, 8);
                for (int part = 0; part < 14; ++part) {
                    rig.obstacle = std::max(rig.carriage, between(0, 1) < .4 ? 1e9 : between(.05, 1) * window);
                    rig.soft = between(0, 1) < .5 ? 0 : between(0, 80);
                    rig.limited = between(0, 1) < .8;
                    rig.run(between(.02, .5) * cycle);
                }
                const auto &play = rig.play;
                char text[100];
                double against = 0;
                for (size_t i = 1; i < play.heights.size(); ++i) {
                    const double moved = play.heights[i] - play.heights[i - 1];
                    std::snprintf(text, sizeof(text), "speed %.0f %%, round %d, row %zu: %.3f of the drawing's way out",
                                  fraction * 100, round, i, moved / fastest);
                    TEST_ASSERT_TRUE_MESSAGE(moved <= fastest * 1.01, text);
                    against = moved > 0 && play.drawings[i] < play.drawings[i - 1] ? against + moved : 0;
                    TEST_ASSERT_TRUE_MESSAGE(against < 1, text);
                    if (play.modes[i] != Mode::Held) continue;
                    ++waited;
                    setOut += moved > 0;
                }
                checkSmooth(play.heights, play.machine.span, 1.6 * acceleration, text);
            }
    TEST_ASSERT_GREATER_THAN_UINT(100000, waited);
    TEST_ASSERT_GREATER_THAN_UINT(20000, setOut);
}

void test_any_drawing_against_anything_stays_smooth_and_inside_the_window() {
    std::mt19937 random(2970);
    const auto between = [&](double low, double high) {
        return std::uniform_real_distribution<double>(low, high)(random);
    };
    for (int round = 0; round < 250; ++round) {
        std::vector<int> points(16 << (round % 4));
        double at = between(0, 255);
        for (auto &point : points) {
            if (between(0, 1) < .8) at = std::max(0., std::min(255., at + between(-90, 90) * 16 / points.size()));
            point = static_cast<int>(at);
        }
        const double window = between(20, 200);
        Rig rig(Play(points, window, between(.03, 1), 500 + static_cast<uint32_t>(between(0, 4000))));
        char text[60];
        std::snprintf(text, sizeof(text), "round %d", round);
        for (int part = 0; part < 14; ++part) {
            rig.obstacle = between(0, 1) < .3 ? 1e9 : between(0, 1) < .5 ? rig.carriage + between(0, 20) : between(0, window);
            // Nothing puts itself between the carriage and where it is.
            rig.obstacle = std::max(rig.obstacle, rig.carriage);
            rig.soft = between(0, 1) < .5 ? 0 : between(0, 80);
            rig.limited = between(0, 1) < .9;
            rig.inMotor = round % 5 > 0;
            const double what = between(0, 1);
            if (what < .15) rig.play.setSpeed(0);
            else if (what < .5) rig.play.setSpeed(between(.03, 1));
            rig.run(between(.05, .8));
        }
        checkSmooth(rig.play.heights, rig.play.machine.span, 2.2 * acceleration, text);
    }
}

}  // namespace

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_glide_starts_at_the_commands_speed_and_ends_at_rest);
    RUN_TEST(test_a_drawing_that_is_not_held_has_an_empty_part);
    RUN_TEST(test_the_command_waits_for_the_turn_and_comes_back_with_the_drawing);
    RUN_TEST(test_a_dip_that_stays_further_out_does_not_move_the_carriage);
    RUN_TEST(test_a_hold_that_is_seen_after_the_turn_shortens_the_rest_of_the_way);
    RUN_TEST(test_the_command_stops_in_forty_milliseconds_and_never_past_the_top);
    RUN_TEST(test_a_command_on_its_way_out_again_stops_for_the_turn_and_for_speed_zero);
    RUN_TEST(test_a_command_that_comes_back_is_at_rest_before_it_goes_out_again);
    RUN_TEST(test_a_place_the_drawing_never_goes_below_is_not_waited_at);
    RUN_TEST(test_a_held_carriage_stops_the_command_and_a_passed_ceiling_goes_back);
    RUN_TEST(test_a_free_carriage_changes_nothing);
    RUN_TEST(test_a_carriage_that_is_only_slowed_gets_its_lead_out_before_the_turn);
    RUN_TEST(test_a_waiting_command_follows_a_carriage_that_gives_way);
    RUN_TEST(test_a_command_that_ran_on_comes_back_to_a_short_lead);
    RUN_TEST(test_the_lead_comes_out_before_the_turn_and_stays_out);
    RUN_TEST(test_a_free_carriage_plays_the_drawing_as_it_is);
    RUN_TEST(test_a_drawing_plays_on_against_a_wall_and_keeps_its_time);
    RUN_TEST(test_a_waiting_command_stays_close_to_the_carriage);
    RUN_TEST(test_the_way_back_starts_at_the_carriage_not_ahead_of_it);
    RUN_TEST(test_something_soft_is_followed_and_never_faster_than_the_drawing);
    RUN_TEST(test_without_the_wall_the_command_is_the_drawing_again_within_a_cycle);
    RUN_TEST(test_the_command_never_goes_out_faster_than_the_drawing_or_against_it);
    RUN_TEST(test_any_drawing_against_anything_stays_smooth_and_inside_the_window);
    return UNITY_END();
}
