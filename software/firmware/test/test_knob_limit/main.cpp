#include <unity.h>

#include <cmath>
#include <optional>

#include "guard_logic.h"
#include "knob_filter.h"
#include "knob_limit.h"

// How every mode opens, as it is in the firmware.
#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"

using knob_limit::HandOnKnob;
using knob_limit::Requests;

// services/knobLimit.cpp keeps the hand on the knob in the firmware.
static bool handOnTheKnob = false;
namespace knobLimit {
bool handHolds() { return handOnTheKnob; }
}  // namespace knobLimit

namespace {

// The play page's loop around the rules, with the same arithmetic as
// play_controls.cpp: one reading every 8 ms, averaged like the firmware's.
struct Machine {
    HandOnKnob hand;
    Requests requests;
    knob_filter::MovingAverage average;
    knob_filter::TurnDetector quickTurn;
    bool knobIsLimit = true;  // what the controllers left the setting at
    std::optional<float> asked;
    bool lastFromBluetooth = false;
    bool connected = false;
    float pot = 0;       // where the knob stands, or what the open pin reads
    float noise = 0;     // swing of a single sample
    bool remotePlugged = true;
    bool screenWorks = true;
    float speed = 0;     // what the machine runs at
    float highest = 0;   // the fastest it ran since watch()
    uint32_t now = 1000;
    uint32_t answers = 1;
    bool missing = false;
    int misses = 0;      // transfers the plugged-in remote's screen will miss

    explicit Machine(float knob = 0) : pot(knob) { fill(); }

    void fill() {
        for (int sample = 0; sample < knob_filter::MovingAverage::capacity; ++sample) push();
        quickTurn.reset(average.percent(), now);
    }
    void push() {
        static uint32_t seed = 1;
        seed = seed * 1103515245u + 12345u;
        const float swing = noise * (static_cast<float>((seed >> 16) & 0x7fff) / 16383.5f - 1.0f);
        average.push(static_cast<uint16_t>(std::fmin(4095.0f, std::fmax(0.0f, (pot + swing) * 40.96f))));
    }
    void step() {
        now += 8;
        // The header bar's row, four times a second.
        if (now % 256 < 8) {
            missing = !remotePlugged || !screenWorks || misses > 0;
            if (misses > 0) --misses;
            if (!missing) ++answers;
        }
        for (int sample = 0; sample < 4; ++sample) push();
        const float knob = average.percent();
        if (quickTurn.turned(knob, now) && knob < speed) lastFromBluetooth = false;
        if (guard_logic::knobTakesSpeedBack(connected, asked.has_value(), asked.value_or(0), knob, 1.0f)) {
            asked.reset();
            lastFromBluetooth = false;
        }
        hand.read({knob, answers, missing, !knobIsLimit && asked.has_value(), connected}, now);
        speed = knob_limit::machineSpeed({
            .knob = knob,
            .asked = asked,
            .capped = knobIsLimit,
            .heldLevel = hand.holds() ? std::optional<float>(hand.level()) : std::nullopt,
            .controllerSpokeLast = lastFromBluetooth,
        });
        highest = std::fmax(highest, speed);
    }
    void run(uint32_t ms) {
        for (const uint32_t until = now + ms; now < until;) step();
    }
    void watch() { highest = 0; }
    void turnKnob(float to, uint32_t ms) {
        const float from = pot;
        const int steps = ms / 8;
        for (int index = 1; index <= steps; ++index) {
            pot = from + (to - from) * index / steps;
            step();
        }
        pot = to;
    }

    void connect() { connected = true; }
    void switchLimitOff(uint16_t link) {
        if (requests.switchOff(link)) knobIsLimit = false;
    }
    void switchLimitOn() {
        requests.switchOn();
        knobIsLimit = true;
    }
    void disconnect(uint16_t link, bool last = true) {
        requests.disconnected(link);
        if (requests.comesBack()) knobIsLimit = true;
        if (last) connected = false;
    }
    bool limits() const { return knobIsLimit || hand.holds(); }
    // go:strokeEngine from the menu. False when the machine waits for the knob.
    bool startOverBluetooth() {
        const bool alone = guard_logic::startsUnderBluetoothSpeed(true, limits());
        if (!guard_logic::isPreflightSafeLogic(average.percent(), 1.0f, alone)) return false;
        openMode(alone);
        return true;
    }
    void startAtMachine() {
        hand.startedAtMachine();
        openMode(false);
    }
    void openMode(bool underBluetoothSpeed) {
        handOnTheKnob = hand.holds();
        settings.speedBLE = asked;
        bleState.lastSpeedCommandWasFromBLE = false;
        bleState.startingUnderBluetoothSpeed = underBluetoothSpeed;
        startModeSpeed(knobIsLimit);
        bleState.startingUnderBluetoothSpeed = false;
        asked = settings.speedBLE;
        lastFromBluetooth = wasLastSpeedCommandFromBLE();
    }
    void setSpeed(float percent) {
        asked = percent;
        lastFromBluetooth = true;
    }
};

constexpr uint16_t remote = 1, stranger = 2;

Machine playing(float knob, float askedSpeed) {
    Machine machine(knob);
    machine.connect();
    machine.switchLimitOff(remote);
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(askedSpeed);
    machine.run(1000);
    TEST_ASSERT_EQUAL_FLOAT(askedSpeed, machine.speed);
    return machine;
}

}  // namespace

void setUp(void) {}
void tearDown(void) {}

// ─── As before for whoever leaves the knob alone ───

void test_a_remote_with_the_knob_at_zero_has_the_speed_from_start_to_end(void) {
    Machine machine = playing(0, 60);
    machine.noise = 1.5f;
    for (const float asked : {20.0f, 100.0f, 5.0f, 0.0f, 45.0f}) {
        machine.setSpeed(asked);
        machine.run(30000);
        TEST_ASSERT_EQUAL_FLOAT(asked, machine.speed);
        TEST_ASSERT_FALSE(machine.hand.holds());
    }
}

void test_a_knob_that_rests_anywhere_changes_nothing_in_an_hour(void) {
    for (const float rest : {3.0f, 40.0f, 97.0f}) {
        Machine machine = playing(rest, 60);
        machine.noise = 2.0f;  // of a single sample
        for (int minute = 0; minute < 60; ++minute) {
            machine.run(60000);
            TEST_ASSERT_FALSE(machine.hand.holds());
            TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
        }
    }
}

void test_a_knob_turned_up_is_no_turn_against_the_controller(void) {
    Machine machine = playing(0, 60);
    machine.turnKnob(80, 500);
    machine.run(2000);
    TEST_ASSERT_FALSE(machine.hand.holds());
    // The controller's next word counts, whole.
    machine.setSpeed(70);
    machine.run(2000);
    TEST_ASSERT_EQUAL_FLOAT(70, machine.speed);
}

void test_a_pulled_out_remote_changes_nothing(void) {
    for (const float open : {0.0f, 12.0f}) {
        for (int phase = 0; phase < 32; ++phase) {
            Machine machine = playing(60, 40);
            machine.run(phase * 8);
            machine.remotePlugged = false;
            machine.pot = open;  // what the open pin reads
            machine.run(5000);
            TEST_ASSERT_FALSE(machine.hand.holds());
            machine.setSpeed(40);  // the controller's next word
            machine.run(1000);
            TEST_ASSERT_EQUAL_FLOAT(40, machine.speed);
            // Plugged in again with the knob at zero: still nobody's turn.
            machine.remotePlugged = true;
            machine.pot = 0;
            machine.run(2000);
            TEST_ASSERT_FALSE(machine.hand.holds());
        }
    }
}

// A transfer that the screen missed says nothing about the knob.
void test_missed_transfers_do_not_lose_a_turn(void) {
    for (const uint32_t turnMs : {80u, 400u, 1000u, 3000u, 10000u}) {
        for (const int misses : {1, 2, 3}) {
            for (uint32_t before = 0; before < turnMs + 500; before += 88) {
                Machine machine = playing(60, 40);
                for (uint32_t passed = 0; passed < turnMs + 4000; passed += 8) {
                    if (passed == before) machine.misses = misses;
                    machine.pot = 60.0f - 60.0f * std::fmin(1.0f, static_cast<float>(passed) / turnMs);
                    machine.step();
                }
                TEST_ASSERT_TRUE(machine.hand.holds());
                TEST_ASSERT_EQUAL_FLOAT(0, machine.speed);
            }
        }
    }
}

// The plug of a remote that nobody turns loses its contact for a moment.
void test_a_loose_plug_is_no_turn(void) {
    for (uint32_t phase = 0; phase < 256; phase += 8) {
        for (const uint32_t goneMs : {300u, 600u, 900u, 1500u}) {
            Machine machine = playing(60, 40);
            machine.run(phase);
            machine.remotePlugged = false;
            machine.pot = 0;
            machine.run(goneMs);
            machine.remotePlugged = true;
            machine.pot = 60;
            machine.run(2000);
            TEST_ASSERT_FALSE(machine.hand.holds());
        }
    }
}

void test_a_remote_that_was_never_there_changes_nothing(void) {
    Machine machine(0);
    machine.remotePlugged = false;
    machine.missing = true;
    machine.connect();
    machine.switchLimitOff(remote);
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(50);
    for (int swing = 0; swing < 200; ++swing) {
        machine.pot = swing % 2 ? 30.0f : 0.0f;  // an open pin wanders
        machine.run(400);
        machine.setSpeed(50);
        machine.step();
        TEST_ASSERT_EQUAL_FLOAT(50, machine.speed);
        TEST_ASSERT_FALSE(machine.hand.holds());
    }
}

// ─── A wired remote whose screen has failed: its knob still counts ───

namespace {
Machine playingWithoutScreen(float knob, float askedSpeed) {
    Machine machine(knob);
    machine.screenWorks = false;
    machine.missing = true;
    machine.connect();
    machine.switchLimitOff(remote);
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(askedSpeed);
    machine.run(4000);
    TEST_ASSERT_EQUAL_FLOAT(askedSpeed, machine.speed);
    TEST_ASSERT_FALSE(machine.hand.holds());
    return machine;
}
}  // namespace

void test_without_a_screen_the_knob_holds_every_controller_back(void) {
    for (const float noise : {0.0f, 1.5f}) {
        for (const uint32_t turnMs : {80u, 300u, 1000u, 5000u}) {
            Machine machine = playingWithoutScreen(100, 20);
            machine.noise = noise;
            machine.turnKnob(50, turnMs);
            machine.run(500);
            TEST_ASSERT_TRUE(machine.hand.holds());
            TEST_ASSERT_FLOAT_WITHIN(0.5f, 10, machine.speed);
            machine.switchLimitOff(remote);
            machine.setSpeed(30);  // asking again is no way around it
            machine.run(1000);
            TEST_ASSERT_FLOAT_WITHIN(0.5f, 15, machine.speed);
            machine.turnKnob(0, turnMs);
            machine.run(500);
            machine.watch();
            machine.switchLimitOff(remote);
            machine.setSpeed(30);
            machine.run(3000);
            TEST_ASSERT_LESS_THAN_FLOAT(0.5f, machine.highest);
            machine.turnKnob(60, turnMs);
            machine.run(1000);
            TEST_ASSERT_FLOAT_WITHIN(0.5f, 18, machine.speed);
            machine.turnKnob(100, turnMs);  // all the way up gives it back
            machine.run(1000);
            TEST_ASSERT_FALSE(machine.hand.holds());
            TEST_ASSERT_EQUAL_FLOAT(30, machine.speed);
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(30.01f, machine.highest);
        }
    }
}

// The screen fails while somebody plays, before the turn or after it.
void test_a_screen_that_fails_during_play_leaves_the_knob_in_charge(void) {
    Machine before = playing(80, 40);
    before.screenWorks = false;
    before.run(4000);
    TEST_ASSERT_EQUAL_FLOAT(40, before.speed);
    before.turnKnob(20, 300);
    before.setSpeed(40);
    before.run(500);
    TEST_ASSERT_TRUE(before.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 8, before.speed);

    Machine after = playing(80, 40);
    after.turnKnob(40, 300);
    after.run(500);
    TEST_ASSERT_TRUE(after.hand.holds());
    after.screenWorks = false;
    after.run(3000);
    after.turnKnob(20, 300);
    after.setSpeed(40);
    after.run(500);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 8, after.speed);
    after.turnKnob(100, 300);
    after.run(3000);
    TEST_ASSERT_FALSE(after.hand.holds());
    TEST_ASSERT_EQUAL_FLOAT(40, after.speed);
}

// The board pulls an input without a remote to zero.
void test_without_a_remote_nothing_ever_holds_the_controller_back(void) {
    Machine machine = playingWithoutScreen(0, 50);
    for (int minute = 0; minute < 10; ++minute) {
        machine.run(60000);
        machine.setSpeed(50);
        machine.step();
        TEST_ASSERT_EQUAL_FLOAT(50, machine.speed);
        TEST_ASSERT_FALSE(machine.hand.holds());
    }
}

// Pulling out a remote without a screen looks like a turn to zero: when in
// doubt the machine gets slower, never faster.
void test_pulling_out_a_remote_without_a_screen_stops_the_machine(void) {
    Machine machine = playingWithoutScreen(60, 40);
    machine.remotePlugged = false;
    machine.pot = 0;
    machine.run(1000);
    machine.watch();
    machine.setSpeed(40);
    machine.run(5000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f, machine.highest);
}

// xToys and Intiface: no word about who drives, a speed of 100 and then
// targets; the limit is off from the first write.
void test_the_text_commands_of_other_apps_keep_their_speed(void) {
    Machine machine(0);
    machine.connect();
    machine.switchLimitOff(remote);
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(100);
    machine.run(60000);
    TEST_ASSERT_EQUAL_FLOAT(100, machine.speed);
    TEST_ASSERT_FALSE(machine.limits());
}

// Storylines leaves the limit on: the knob is the person's speed for the
// story, up and down, and nothing is held.
void test_a_story_that_leaves_the_limit_on_follows_the_knob(void) {
    Machine machine(0);
    machine.connect();
    machine.switchLimitOn();
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(80);
    for (const float knob : {50.0f, 10.0f, 90.0f, 0.0f, 50.0f}) {
        machine.turnKnob(knob, 400);
        machine.run(500);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, knob * 0.8f, machine.speed);
        TEST_ASSERT_FALSE(machine.hand.holds());
    }
}

// The Test Rig's play script: limit off, start, speeds, stop, menu, again.
void test_the_play_script_runs_twice_on_one_connection(void) {
    Machine machine(0);
    machine.connect();
    machine.switchLimitOff(remote);
    for (int round = 0; round < 2; ++round) {
        TEST_ASSERT_TRUE(machine.startOverBluetooth());
        for (const float asked : {10.0f, 30.0f, 0.0f}) {
            machine.setSpeed(asked);
            machine.run(5000);
            TEST_ASSERT_EQUAL_FLOAT(asked, machine.speed);
        }
        machine.now += 3000;  // the menu
    }
}

void test_playing_with_the_knob_while_a_remote_waits_is_no_turn_against_it(void) {
    // Started with the button, played with the knob, the remote connected.
    Machine machine(0);
    machine.connect();
    machine.switchLimitOff(remote);
    machine.startAtMachine();
    for (const float knob : {60.0f, 20.0f, 40.0f}) {
        machine.turnKnob(knob, 400);
        machine.run(500);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, knob, machine.speed);
    }
    TEST_ASSERT_FALSE(machine.hand.holds());
    // The remote takes over as it does today.
    machine.setSpeed(50);
    machine.run(500);
    TEST_ASSERT_EQUAL_FLOAT(50, machine.speed);
}

// ─── The knob wins when a person turns it down ───

void test_turning_the_knob_to_zero_stops_and_no_controller_starts_it_again(void) {
    for (const uint32_t turnMs : {80u, 400u, 3000u, 20000u}) {
        Machine machine = playing(40, 60);
        machine.turnKnob(0, turnMs);
        machine.run(1200);
        TEST_ASSERT_TRUE(machine.hand.holds());
        machine.watch();
        for (const float asked : {100.0f, 1.0f, 60.0f}) {
            machine.setSpeed(asked);
            machine.run(3000);
        }
        TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, machine.highest);
    }
}

void test_a_knob_turned_part_way_down_caps_the_speed(void) {
    Machine machine = playing(80, 60);
    machine.turnKnob(30, 300);
    machine.run(1000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 18, machine.speed);
    machine.setSpeed(60);
    machine.run(1000);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 18, machine.speed);
    machine.setSpeed(100);
    machine.run(1000);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 30, machine.speed);
}

void test_the_knob_can_only_lower_what_a_controller_asks_for(void) {
    Machine machine = playing(70, 35);
    machine.turnKnob(20, 300);
    machine.run(1000);
    machine.setSpeed(35);
    machine.watch();
    machine.turnKnob(100, 2000);
    machine.run(2000);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(35.01f, machine.highest);
}

void test_a_turn_too_slow_for_the_quick_rule_counts_as_well(void) {
    // Slower than 2 % in 150 ms the knob changed nothing at all.
    Machine machine = playing(60, 40);
    machine.turnKnob(20, 10000);
    machine.run(1000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 8, machine.speed);
}

void test_a_small_movement_is_not_a_turn(void) {
    Machine machine = playing(50, 60);
    machine.turnKnob(46.5f, 100);
    machine.run(5000);
    TEST_ASSERT_FALSE(machine.hand.holds());
}

// The controller doesn't have to say anything: turned down and all the way up
// again, the machine is back at what was asked and never faster on the way.
void test_down_and_all_the_way_up_never_passes_what_was_asked(void) {
    for (const float rest : {0.0f, 40.0f, 100.0f}) {
        for (const uint32_t turnMs : {80u, 400u, 3000u}) {
            Machine machine = playing(rest, 60);
            machine.watch();
            machine.turnKnob(100, turnMs);
            machine.run(500);
            machine.turnKnob(20, turnMs);
            machine.run(1000);
            TEST_ASSERT_TRUE(machine.hand.holds());
            TEST_ASSERT_FLOAT_WITHIN(0.5f, 12, machine.speed);
            machine.turnKnob(100, turnMs);
            machine.run(1000);
            TEST_ASSERT_FALSE(machine.hand.holds());
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.01f, machine.highest);
            TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
        }
    }
}

// Nobody asked for speed: the controller has started the mode and said nothing
// yet, or it has paused. Turning the wired knob moves nothing.
void test_the_knob_moves_nothing_while_the_controller_asks_for_none(void) {
    for (const bool paused : {false, true}) {
        for (const bool limitOn : {false, true}) {
            Machine machine(0);
            machine.connect();
            machine.switchLimitOff(remote);
            TEST_ASSERT_TRUE(machine.startOverBluetooth());
            if (paused) {
                machine.setSpeed(60);
                machine.run(1000);
                machine.setSpeed(0);
                machine.run(1000);
            }
            if (limitOn) machine.switchLimitOn();
            machine.watch();
            for (const uint32_t turnMs : {80u, 400u, 5000u}) {
                for (const float knob : {100.0f, 30.0f, 60.0f, 0.0f, 100.0f, 0.0f}) {
                    machine.turnKnob(knob, turnMs);
                    machine.run(1000);
                }
            }
            TEST_ASSERT_EQUAL_FLOAT(0, machine.highest);
        }
    }
}

// The controller goes and leaves the knob where it stands: the machine stands
// still until the person has turned the knob to zero and up again.
void test_a_knob_left_up_moves_nothing_when_the_controller_has_gone(void) {
    for (const bool held : {false, true}) {
        for (const float left : {50.0f, 90.0f}) {
            Machine machine = playing(100, 60);
            if (held) machine.turnKnob(left, 300);
            else machine.pot = 100;
            machine.run(1000);
            TEST_ASSERT_EQUAL(held, machine.hand.holds());
            machine.disconnect(remote);
            machine.setSpeed(0);  // the end of the lost controller's speed
            machine.run(8);
            machine.watch();
            machine.run(60000);
            machine.turnKnob(100, 500);
            machine.run(5000);
            TEST_ASSERT_EQUAL_FLOAT(0, machine.highest);
            // At zero, which is a reading under 1 %, the knob counts again.
            machine.turnKnob(0, 500);
            machine.run(1000);
            TEST_ASSERT_LESS_THAN_FLOAT(1, machine.highest);
            machine.turnKnob(30, 500);
            machine.run(1000);
            TEST_ASSERT_FLOAT_WITHIN(0.5f, 30, machine.speed);
        }
    }
}

// ─── A worn or dirty knob ───

// Two samples in a row that read nothing move the average by 4 %.
void test_two_bad_readings_in_a_row_are_not_a_turn(void) {
    Machine machine = playing(100, 60);
    machine.watch();
    for (int second = 0; second < 600; ++second) {
        machine.average.push(0);
        machine.average.push(0);
        machine.run(1000);
        TEST_ASSERT_FALSE(machine.hand.holds());
        TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
    }
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.01f, machine.highest);
}

// The knob reads `jump` percent lower for `ms`, at every moment of the
// firmware's looks. True when that ever counted as a turn.
bool jumpCounts(float rest, float jump, uint32_t ms) {
    for (uint32_t phase = 0; phase < 256; phase += 8) {
        Machine machine = playing(rest, 60);
        machine.run(phase);
        machine.watch();
        machine.pot = rest - jump;
        bool counted = false;
        for (uint32_t passed = 0; passed < ms + 500; passed += 8) {
            if (passed >= ms) machine.pot = rest;
            machine.step();
            counted = counted || machine.hand.holds();
        }
        TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.01f, machine.highest);
        if (counted) return true;
    }
    return false;
}

void test_a_jump_counts_only_when_it_is_large_and_lasts(void) {
    for (const float rest : {100.0f, 60.0f, 30.0f}) {
        for (const float jump : {1.0f, 2.0f, 3.0f, 4.0f, 4.5f}) TEST_ASSERT_FALSE(jumpCounts(rest, jump, 3000));
        // Larger ones only when they last longer than a tenth of a second.
        for (const float jump : {6.0f, 10.0f, 30.0f}) {
            TEST_ASSERT_FALSE(jumpCounts(rest, jump, 120));
            TEST_ASSERT_TRUE(jumpCounts(rest, jump, 1000));
        }
    }
}

void test_a_long_jump_of_a_knob_that_rests_all_the_way_up_ends_by_itself(void) {
    Machine machine = playing(100, 60);
    machine.pot = 40;
    machine.run(1000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    machine.watch();
    machine.pot = 100;
    machine.run(1000);
    TEST_ASSERT_FALSE(machine.hand.holds());
    TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
    TEST_ASSERT_LESS_OR_EQUAL_FLOAT(60.01f, machine.highest);
}

void test_a_start_over_bluetooth_keeps_the_cap(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(15, 300);
    machine.run(1000);
    // Menu and start again: it waits for the knob, as with the limit on.
    machine.now += 5000;
    TEST_ASSERT_FALSE(machine.startOverBluetooth());
    machine.turnKnob(0, 300);
    machine.run(500);
    TEST_ASSERT_TRUE(machine.startOverBluetooth());
    machine.setSpeed(100);
    machine.watch();
    machine.run(3000);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, machine.highest);
}

// The remote shows 0 after the start and says nothing. Whoever turns the knob
// up now wants to give the remote its speed back, not to play with the knob.
void test_the_knob_is_not_the_speed_after_a_start_over_bluetooth_that_it_held_back(void) {
    for (const float up : {100.0f, 93.0f, 50.0f}) {
        for (const uint32_t turnMs : {80u, 400u, 5000u}) {
            for (const int starts : {1, 3}) {
                Machine machine = playing(40, 60);
                machine.turnKnob(0, 300);
                machine.run(1000);
                TEST_ASSERT_TRUE(machine.hand.holds());
                machine.watch();
                for (int start = 0; start < starts; ++start) {
                    machine.now += 5000;  // the menu
                    TEST_ASSERT_TRUE(machine.startOverBluetooth());
                    machine.run(1000);
                }
                machine.turnKnob(up, turnMs);
                machine.run(5000);
                TEST_ASSERT_EQUAL_FLOAT(0, machine.highest);
                // The remote's next word counts: whole with the knob all the
                // way up, else as far as the knob is up.
                TEST_ASSERT_EQUAL(up < HandOnKnob::fullPercent, machine.hand.holds());
                machine.setSpeed(60);
                machine.run(1000);
                TEST_ASSERT_FLOAT_WITHIN(0.5f, machine.hand.holds() ? up * 0.6f : 60.0f, machine.speed);
            }
        }
    }
}

// A controller that chose the limit itself has given the knob the speed until
// its first word, in this start as in any other.
void test_a_start_with_the_limit_on_leaves_the_knob_the_speed(void) {
    for (const bool held : {false, true}) {
        Machine machine = playing(40, 60);
        if (held) machine.turnKnob(0, 300);
        else machine.pot = 0, machine.fill();
        machine.run(1000);
        machine.switchLimitOn();
        TEST_ASSERT_TRUE(machine.startOverBluetooth());
        machine.turnKnob(30, 500);
        machine.run(500);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 30, machine.speed);
        machine.setSpeed(50);
        machine.run(500);
        TEST_ASSERT_FLOAT_WITHIN(0.5f, 15, machine.speed);
    }
}

void test_neither_asking_again_nor_a_new_connection_lifts_the_cap(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.watch();
    machine.switchLimitOn();
    machine.switchLimitOff(remote);
    machine.setSpeed(80);
    machine.run(2000);
    machine.disconnect(remote);
    machine.run(4000);
    machine.connect();
    machine.switchLimitOff(stranger);
    machine.setSpeed(100);
    machine.run(2000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0, machine.highest);
}

void test_a_start_with_the_button_gives_the_controller_its_speed_back(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.startAtMachine();
    machine.setSpeed(60);
    machine.run(2000);
    TEST_ASSERT_FALSE(machine.hand.holds());
    TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
}

void test_turning_the_knob_all_the_way_up_gives_the_speed_back_without_a_jump(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.setSpeed(60);
    float before = machine.speed;
    for (int percent = 1; percent <= 100; ++percent) {
        machine.pot = percent;
        for (int index = 0; index < 5; ++index) {
            machine.step();
            // At most the last few percent of what was asked, at once.
            TEST_ASSERT_LESS_OR_EQUAL_FLOAT(before + 10.0f, machine.speed);
            before = machine.speed;
        }
    }
    machine.run(1000);
    TEST_ASSERT_FALSE(machine.hand.holds());
    TEST_ASSERT_EQUAL_FLOAT(60, machine.speed);
    // The remote never repeated its wish, and has the speed alone again.
    machine.setSpeed(100);
    machine.run(500);
    TEST_ASSERT_EQUAL_FLOAT(100, machine.speed);
}

void test_turning_it_half_way_up_keeps_the_cap(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.turnKnob(50, 300);
    machine.run(1000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    machine.setSpeed(100);
    machine.run(1000);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 50, machine.speed);
}

void test_a_remote_pulled_out_while_the_knob_holds_never_speeds_up(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(10, 300);
    machine.run(1000);
    machine.setSpeed(100);
    machine.run(500);
    machine.watch();
    machine.remotePlugged = false;
    machine.pot = 100;  // the open pin reads high
    machine.run(10000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 10, machine.highest);
}

// The same with a new start in between, after a while on the menu.
void test_a_remote_pulled_out_while_the_knob_holds_stays_slow_after_a_new_start(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.remotePlugged = false;
    machine.missing = true;
    machine.pot = 100;  // the open pin reads high
    machine.now += 60000;
    machine.fill();
    machine.switchLimitOff(remote);
    if (machine.startOverBluetooth()) machine.setSpeed(60);
    machine.watch();
    machine.run(10000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    TEST_ASSERT_LESS_THAN_FLOAT(0.5f, machine.highest);
}

void test_the_wired_remote_alone_ends_the_cap_when_it_is_turned_up(void) {
    Machine machine = playing(40, 60);
    machine.turnKnob(0, 300);
    machine.run(1000);
    machine.disconnect(remote);
    machine.setSpeed(0);  // the end of the lost controller's speed
    machine.run(2000);
    TEST_ASSERT_TRUE(machine.hand.holds());
    machine.turnKnob(30, 500);
    machine.run(500);
    TEST_ASSERT_FALSE(machine.hand.holds());
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 30, machine.speed);
}

// ─── The controller's choice ends with the controller ───

void test_the_limit_comes_back_when_the_controller_leaves(void) {
    Requests requests;
    TEST_ASSERT_FALSE(requests.comesBack());
    TEST_ASSERT_TRUE(requests.switchOff(remote));
    TEST_ASSERT_FALSE(requests.comesBack());
    requests.disconnected(stranger);
    TEST_ASSERT_FALSE(requests.comesBack());
    requests.disconnected(remote);
    TEST_ASSERT_TRUE(requests.comesBack());
    TEST_ASSERT_FALSE(requests.comesBack());
}

void test_a_second_controller_that_asked_keeps_it_off(void) {
    Requests requests;
    requests.switchOff(remote);
    requests.switchOff(remote);
    requests.switchOff(stranger);
    requests.disconnected(remote);
    TEST_ASSERT_FALSE(requests.comesBack());
    requests.disconnected(stranger);
    TEST_ASSERT_TRUE(requests.comesBack());
}

void test_a_remote_that_reconnects_before_the_old_link_is_gone_keeps_it_off(void) {
    Requests requests;
    requests.switchOff(remote);
    requests.switchOff(stranger);  // the same remote on its new link
    requests.disconnected(remote);
    TEST_ASSERT_FALSE(requests.comesBack());
}

void test_switching_the_limit_on_counts_for_everybody(void) {
    Requests requests;
    requests.switchOff(remote);
    requests.switchOff(stranger);
    requests.switchOn();
    requests.disconnected(remote);
    requests.disconnected(stranger);
    TEST_ASSERT_FALSE(requests.comesBack());
}

void test_a_full_list_leaves_the_limit_on(void) {
    Requests requests;
    for (int link = 0; link < Requests::capacity; ++link)
        TEST_ASSERT_TRUE(requests.switchOff(static_cast<uint16_t>(link)));
    TEST_ASSERT_FALSE(requests.switchOff(100));
    TEST_ASSERT_TRUE(requests.switchOff(3));
}

void test_the_next_controller_starts_with_the_limit_on(void) {
    Machine machine = playing(0, 60);
    machine.disconnect(remote);
    machine.run(100);
    machine.connect();
    machine.turnKnob(30, 300);
    machine.run(500);
    TEST_ASSERT_TRUE(machine.limits());
    TEST_ASSERT_FALSE(machine.startOverBluetooth());
}

// ─── What a mode opens with ───

// Every case of the rule, through the function that every mode opens with.
// Each of the two reasons is enough by itself.
void test_a_mode_opens_at_the_controllers_zero_for_either_reason(void) {
    struct {
        const char *what;
        bool underBluetoothSpeed, capped, handHolds, atZero;
    } const cases[] = {
        {"nobody drives", false, false, false, false},
        {"the button, under the cap", false, true, false, false},
        {"a hand, under the cap", false, true, true, false},
        {"a hand alone", false, false, true, true},
        {"a controller alone", true, false, false, true},
        {"a controller and a hand", true, false, true, true},
    };
    for (const auto &one : cases) {
        TEST_ASSERT_EQUAL_MESSAGE(
            one.atZero, knob_limit::opensAtControllerZero(one.underBluetoothSpeed, one.capped, one.handHolds), one.what);
        settings = {};
        settings.speed = 60;
        bleState = {};
        bleState.startingUnderBluetoothSpeed = one.underBluetoothSpeed;
        handOnTheKnob = one.handHolds;
        startModeSpeed(one.capped);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, settings.speed, one.what);
        const float speed = knob_limit::machineSpeed({
            .knob = 80,
            .asked = settings.speedBLE,
            .capped = one.capped,
            .heldLevel = one.handHolds ? std::optional<float>(80) : std::nullopt,
            .controllerSpokeLast = wasLastSpeedCommandFromBLE(),
        });
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(one.atZero ? 0 : 80, speed, one.what);
    }
    bleState = {};
    handOnTheKnob = false;
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_remote_with_the_knob_at_zero_has_the_speed_from_start_to_end);
    RUN_TEST(test_a_knob_that_rests_anywhere_changes_nothing_in_an_hour);
    RUN_TEST(test_a_knob_turned_up_is_no_turn_against_the_controller);
    RUN_TEST(test_a_pulled_out_remote_changes_nothing);
    RUN_TEST(test_missed_transfers_do_not_lose_a_turn);
    RUN_TEST(test_a_loose_plug_is_no_turn);
    RUN_TEST(test_a_remote_that_was_never_there_changes_nothing);
    RUN_TEST(test_without_a_screen_the_knob_holds_every_controller_back);
    RUN_TEST(test_a_screen_that_fails_during_play_leaves_the_knob_in_charge);
    RUN_TEST(test_without_a_remote_nothing_ever_holds_the_controller_back);
    RUN_TEST(test_pulling_out_a_remote_without_a_screen_stops_the_machine);
    RUN_TEST(test_the_text_commands_of_other_apps_keep_their_speed);
    RUN_TEST(test_a_story_that_leaves_the_limit_on_follows_the_knob);
    RUN_TEST(test_the_play_script_runs_twice_on_one_connection);
    RUN_TEST(test_playing_with_the_knob_while_a_remote_waits_is_no_turn_against_it);
    RUN_TEST(test_turning_the_knob_to_zero_stops_and_no_controller_starts_it_again);
    RUN_TEST(test_a_knob_turned_part_way_down_caps_the_speed);
    RUN_TEST(test_the_knob_can_only_lower_what_a_controller_asks_for);
    RUN_TEST(test_a_turn_too_slow_for_the_quick_rule_counts_as_well);
    RUN_TEST(test_a_small_movement_is_not_a_turn);
    RUN_TEST(test_down_and_all_the_way_up_never_passes_what_was_asked);
    RUN_TEST(test_the_knob_moves_nothing_while_the_controller_asks_for_none);
    RUN_TEST(test_a_knob_left_up_moves_nothing_when_the_controller_has_gone);
    RUN_TEST(test_two_bad_readings_in_a_row_are_not_a_turn);
    RUN_TEST(test_a_jump_counts_only_when_it_is_large_and_lasts);
    RUN_TEST(test_a_long_jump_of_a_knob_that_rests_all_the_way_up_ends_by_itself);
    RUN_TEST(test_a_start_over_bluetooth_keeps_the_cap);
    RUN_TEST(test_the_knob_is_not_the_speed_after_a_start_over_bluetooth_that_it_held_back);
    RUN_TEST(test_a_start_with_the_limit_on_leaves_the_knob_the_speed);
    RUN_TEST(test_neither_asking_again_nor_a_new_connection_lifts_the_cap);
    RUN_TEST(test_a_start_with_the_button_gives_the_controller_its_speed_back);
    RUN_TEST(test_turning_the_knob_all_the_way_up_gives_the_speed_back_without_a_jump);
    RUN_TEST(test_turning_it_half_way_up_keeps_the_cap);
    RUN_TEST(test_a_remote_pulled_out_while_the_knob_holds_never_speeds_up);
    RUN_TEST(test_a_remote_pulled_out_while_the_knob_holds_stays_slow_after_a_new_start);
    RUN_TEST(test_the_wired_remote_alone_ends_the_cap_when_it_is_turned_up);
    RUN_TEST(test_the_limit_comes_back_when_the_controller_leaves);
    RUN_TEST(test_a_second_controller_that_asked_keeps_it_off);
    RUN_TEST(test_a_remote_that_reconnects_before_the_old_link_is_gone_keeps_it_off);
    RUN_TEST(test_switching_the_limit_on_counts_for_everybody);
    RUN_TEST(test_a_full_list_leaves_the_limit_on);
    RUN_TEST(test_the_next_controller_starts_with_the_limit_on);
    RUN_TEST(test_a_mode_opens_at_the_controllers_zero_for_either_reason);
    return UNITY_END();
}
