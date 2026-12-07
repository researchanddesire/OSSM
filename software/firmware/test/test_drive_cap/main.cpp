#include <unity.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "../../src/services/ossmHatProtocol.hpp"
#include "../../src/services/ossmHatTxAudit.hpp"
#include "drive_cap_logic.h"

void setUp() {}
void tearDown() {}

using namespace drive_cap;

namespace {

const Model model;

// Test Rig Thailand, 2026-12-07: a cap of 12 % held a wall at 0.064 A and one
// of 15 % at 0.152 A (the drive reported 11.72 % and 14.65 %).
void test_press_cap_matches_the_measured_stall_currents() {
    TEST_ASSERT_FLOAT_WITHIN(0.4f, 11.72f, pressPercent(model, 0.064f, 19.2f));
    TEST_ASSERT_FLOAT_WITHIN(0.4f, 14.65f, pressPercent(model, 0.152f, 19.2f));
    TEST_ASSERT_TRUE(std::isnan(pressPercent(model, 0.0f, 19.2f)));
    TEST_ASSERT_TRUE(std::isnan(pressPercent(model, NAN, 19.2f)));
}

void test_a_stiffer_supply_needs_less_output_for_the_same_push() {
    const float at19 = pressPercent(model, 0.2f, 19.2f);
    const float at24 = pressPercent(model, 0.2f, 24.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, at19 * 19.2f / 24.0f, at24);
    // A reading that cannot be a supply voltage changes nothing.
    TEST_ASSERT_FLOAT_WITHIN(0.001f, at19, pressPercent(model, 0.2f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, at19, pressPercent(model, 0.2f, NAN));
}

void test_the_cap_follows_the_settled_supply_not_each_reading() {
    SupplyAverage supply;
    TEST_ASSERT_TRUE(std::isnan(supply.volts()));
    supply.sample(19.2f, 0);
    TEST_ASSERT_EQUAL_FLOAT(19.2f, supply.volts());
    // One turn-round of a fast pattern pumps the supply to 25 V for 50 ms.
    supply.sample(25.0f, 25);
    supply.sample(25.0f, 50);
    supply.sample(19.2f, 75);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 19.3f, supply.volts());
    // A supply that stays higher is followed within a few seconds.
    for (uint32_t now = 100; now <= 8000; now += 25) supply.sample(24.0f, now);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 24.0f, supply.volts());
    // A reading that cannot be a supply voltage changes nothing.
    supply.sample(NAN, 8025);
    supply.sample(0.0f, 8050);
    TEST_ASSERT_FLOAT_WITHIN(0.2f, 24.0f, supply.volts());
}

void test_register_is_a_whole_percent_within_the_drives_own_value() {
    TEST_ASSERT_EQUAL_UINT16(120, toRegister(11.2f, 560));
    TEST_ASSERT_EQUAL_UINT16(120, toRegister(12.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(130, toRegister(12.01f, 560));
    // Never above the drive's own value, which is passed through as it is.
    TEST_ASSERT_EQUAL_UINT16(560, toRegister(56.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(565, toRegister(80.0f, 565));
    TEST_ASSERT_EQUAL_UINT16(565, toRegister(NAN, 565));
    // Never below the lowest cap that still moves a carriage.
    TEST_ASSERT_EQUAL_UINT16(minimumRegister, toRegister(1.0f, 560));
    TEST_ASSERT_EQUAL_UINT16(minimumRegister, toRegister(-3.0f, 560));
    // The units digit is the stall alarm time: a cap never sets one.
    TEST_ASSERT_EQUAL_UINT16(0, toRegister(17.3f, 565) % 10);
}

void test_a_short_move_peaks_below_its_cruise_speed() {
    // 10 mm at 1000 mm/s2 from rest: sqrt(1000 x 10) = 100 mm/s.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 100.0f, plannedPeakMmS(0, 400.0f, 1000.0f, 10.0f));
    // A long one reaches cruise.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f, plannedPeakMmS(0, 400.0f, 1000.0f, 500.0f));
    // Never below the speed it already has.
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 80.0f, plannedPeakMmS(80.0f, 400.0f, 1000.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 400.0f, plannedPeakMmS(0, -400.0f, 0.0f, 10.0f));
}

void test_envelope_holds_the_peak_then_lets_it_go() {
    Envelope envelope;
    float position = 0;
    uint32_t now = 0;
    // 100 mm/s for 200 ms.
    for (; now <= 200; now += 5) {
        envelope.sample(position, now);
        position += 0.5f;
    }
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.speedMmS());
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.peakSpeedMmS());
    // Stopped: the peak stays for the hold time.
    for (; now <= 1500; now += 5) envelope.sample(position, now);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, envelope.speedMmS());
    TEST_ASSERT_FLOAT_WITHIN(2.0f, 100.0f, envelope.peakSpeedMmS());
    // ...and is gone a few seconds later.
    for (; now <= 9000; now += 5) envelope.sample(position, now);
    TEST_ASSERT_TRUE(envelope.peakSpeedMmS() < 2.0f);
}

void test_envelope_counts_speeding_up_not_slowing_down() {
    Envelope envelope;
    float position = 0, speed = 0;
    uint32_t now = 0;
    // 1000 mm/s2 up to 100 mm/s...
    for (; now < 100; now += 5) {
        envelope.sample(position, now);
        speed += 5.0f;
        position += speed * 0.005f;
    }
    const float gained = envelope.peakAccelMmS2();
    TEST_ASSERT_FLOAT_WITHIN(250.0f, 1000.0f, gained);
    // ...then a brake four times as steep.
    for (; now < 130 && speed > 0; now += 5) {
        envelope.sample(position, now);
        speed -= 20.0f;
        if (speed < 0) speed = 0;
        position += speed * 0.005f;
    }
    for (; now < 200; now += 5) envelope.sample(position, now);
    TEST_ASSERT_EQUAL_FLOAT(gained, envelope.peakAccelMmS2());
}

void test_envelope_ignores_the_counter_being_set() {
    Envelope envelope;
    envelope.sample(0, 0);
    envelope.sample(0, 20);
    envelope.sample(-170.0f, 40);  // translated into the other frame
    envelope.sample(-170.0f, 60);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, envelope.peakSpeedMmS());
    TEST_ASSERT_EQUAL_FLOAT(0.0f, envelope.speedMmS());
}

void test_a_planned_move_raises_the_envelope_before_it_gets_going() {
    Envelope envelope;
    envelope.sample(0, 0);
    envelope.plan(250.0f, 3000.0f, 5);
    TEST_ASSERT_EQUAL_FLOAT(250.0f, envelope.peakSpeedMmS());
    TEST_ASSERT_EQUAL_FLOAT(3000.0f, envelope.peakAccelMmS2());
    envelope.plan(NAN, NAN, 10);
    TEST_ASSERT_EQUAL_FLOAT(250.0f, envelope.peakSpeedMmS());
}

void test_command_history_gives_the_position_at_a_readings_own_time() {
    CommandHistory history;
    float where = 0;
    TEST_ASSERT_FALSE(history.at(0, where));
    for (uint32_t now = 1000; now <= 1100; now += 5) history.add((now - 1000) * 0.1f, now);
    TEST_ASSERT_TRUE(history.at(1050, where));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.0f, where);
    TEST_ASSERT_TRUE(history.at(1052, where));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.2f, where);
    // Ahead of the newest entry, or before the oldest: no answer.
    TEST_ASSERT_FALSE(history.at(1101, where));
    TEST_ASSERT_FALSE(history.at(900, where));
    // Only the newest 64 entries are kept.
    for (uint32_t now = 1105; now <= 2000; now += 5) history.add(0, now);
    TEST_ASSERT_FALSE(history.at(1050, where));
    TEST_ASSERT_TRUE(history.at(1900, where));
}

void test_a_free_carriage_trailing_its_command_is_not_held() {
    PressDetector press;
    // 200 mm/s with the measured 3.5 to 4 mm of lag, carriage keeping up.
    for (uint32_t sequence = 1; sequence < 50; ++sequence)
        TEST_ASSERT_FALSE(press.sample(sequence, 4.0f, 200.0f, 195.0f));
    TEST_ASSERT_EQUAL_UINT32(0, press.presses());
}

void test_a_carriage_left_behind_and_not_moving_is_held_after_two_readings() {
    PressDetector press;
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    // The same reading again is not a second one.
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(2, 2.9f, 20.0f, 0.2f));
    TEST_ASSERT_EQUAL_UINT32(1, press.presses());
    TEST_ASSERT_FALSE(press.holdDue());
    // Beyond the bound the mode stops feeding steps.
    TEST_ASSERT_TRUE(press.sample(3, 3.4f, 20.0f, 0.0f));
    TEST_ASSERT_TRUE(press.holdDue());
    TEST_ASSERT_FALSE(press.brakeDue());
    // It stays held while the command is ahead, whatever the speed...
    TEST_ASSERT_TRUE(press.sample(4, 1.0f, -20.0f, 0.0f));
    // ...and ends when the command has come back to the carriage.
    TEST_ASSERT_FALSE(press.sample(5, 0.5f, -20.0f, -1.0f));
    TEST_ASSERT_FALSE(press.holdDue());
}

void test_one_slow_reading_between_fast_ones_is_not_held() {
    PressDetector press;
    TEST_ASSERT_FALSE(press.sample(1, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.sample(2, 2.5f, 20.0f, 18.0f));
    TEST_ASSERT_FALSE(press.sample(3, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.pressing());
}

void test_a_motor_turning_round_far_behind_a_fast_pattern_is_not_held() {
    PressDetector press;
    // Simple Penetration at 100 % on a 19 V machine, 2026-12-08: the command
    // is 60 mm ahead and running out at 1500 mm/s while the carriage is
    // still coming back, then turns round at 26000 mm/s2.
    TEST_ASSERT_FALSE(press.sample(1, 55.0f, 1500.0f, -800.0f, 0.0f));
    TEST_ASSERT_FALSE(press.sample(2, 60.0f, 1500.0f, -649.0f, 9400.0f));
    TEST_ASSERT_FALSE(press.sample(3, 62.0f, 1500.0f, 220.0f, 26400.0f));
    TEST_ASSERT_FALSE(press.sample(4, 58.0f, 1500.0f, 811.0f, 19800.0f));
    TEST_ASSERT_EQUAL_UINT32(0, press.presses());
    // The same distance behind and stopped is a hold.
    TEST_ASSERT_FALSE(press.sample(5, 60.0f, 1500.0f, 0.0f, -35000.0f));
    TEST_ASSERT_TRUE(press.sample(6, 62.0f, 1500.0f, 0.0f, 0.0f));
    // A carriage creeping into something soft is one too: it gains nothing
    // like what a free motor does.
    PressDetector soft;
    TEST_ASSERT_FALSE(soft.sample(1, 20.0f, 300.0f, 10.0f, 300.0f));
    TEST_ASSERT_TRUE(soft.sample(2, 26.0f, 300.0f, 14.0f, 180.0f));
    // Without an earlier speed to compare with, the older rule stands.
    PressDetector first;
    TEST_ASSERT_FALSE(first.sample(1, 60.0f, 1500.0f, 0.0f));
    TEST_ASSERT_TRUE(first.sample(2, 60.0f, 1500.0f, 0.0f));
}

void test_a_bad_reading_neither_starts_nor_ends_a_press() {
    PressDetector press;
    press.sample(1, 2.5f, 20.0f, 0.5f);
    TEST_ASSERT_FALSE(press.sample(2, NAN, 20.0f, 0.5f));
    TEST_ASSERT_FALSE(press.sample(3, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(4, 2.5f, 20.0f, 0.5f));
    TEST_ASSERT_TRUE(press.sample(5, NAN, 20.0f, 0.5f));
}

void test_a_stream_far_ahead_of_a_held_carriage_is_braked() {
    PressDetector press;
    press.sample(1, 20.0f, 50.0f, 0.0f);
    press.sample(2, 25.0f, 50.0f, 0.0f);
    TEST_ASSERT_TRUE(press.holdDue());
    TEST_ASSERT_FALSE(press.brakeDue());
    press.sample(3, 31.0f, 50.0f, 0.0f);
    TEST_ASSERT_TRUE(press.brakeDue());
}

void test_retraction_gets_the_drives_own_cap_only_once_the_command_is_back() {
    RetractDetector retract;
    // Command on its way back but still ahead of the held carriage: the
    // drive is still pushing out.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 3.0f, 20.0f, true, -20.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 1.0f, 20.0f, false, -20.0f, NAN));
    // Back at the carriage but not past it: a higher cap would still close
    // up on whatever holds the carriage.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, 0.3f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-20.0f, -0.1f, 20.0f, false, -20.0f, NAN));
    // Past the carriage, the drive pulling back: two readings, then up.
    TEST_ASSERT_FALSE(retract.sample(-20.0f, -0.3f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_TRUE(retract.sample(-20.0f, -0.4f, 20.0f, false, -20.0f, NAN));
    TEST_ASSERT_TRUE(retract.retracting());
    // The command stops retracting between two readings: down at once.
    retract.commanded(-1.0f);
    TEST_ASSERT_FALSE(retract.retracting());
}

void test_a_fast_pattern_keeps_the_pressing_cap_unless_the_carriage_is_held_in() {
    RetractDetector retract;
    // Trailing a fast retraction by the usual amount: the pressing cap stays.
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -4.0f, 220.0f, false, -190.0f, NAN));
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -4.0f, 220.0f, false, -190.0f, NAN));
    // 14 mm behind and standing still is held in: two readings, then up.
    TEST_ASSERT_FALSE(retract.sample(-200.0f, -12.0f, 220.0f, false, 0.0f, NAN));
    TEST_ASSERT_TRUE(retract.sample(-200.0f, -14.0f, 220.0f, false, 0.0f, NAN));
}

void test_a_carriage_that_is_only_late_is_not_held_in() {
    // 800 mm/s pattern under a flat cap: the command is 40 mm on its way
    // back while the carriage is still flying out.
    RetractDetector flying;
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FALSE(flying.sample(-800.0f, -40.0f, 800.0f, false, 800.0f, 0.0f));
    // ...then it turns round hard: slow for a reading, but coming back.
    RetractDetector turning;
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -60.0f, 800.0f, false, 90.0f, -15000.0f));
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -70.0f, 800.0f, false, -150.0f, -10000.0f));
    TEST_ASSERT_FALSE(turning.sample(-800.0f, -60.0f, 800.0f, false, -600.0f, -19000.0f));
    // Coming back well behind the command is late too, not held.
    RetractDetector late;
    for (int i = 0; i < 4; ++i)
        TEST_ASSERT_FALSE(late.sample(-800.0f, -40.0f, 800.0f, false, -500.0f, 0.0f));
}

void test_cap_selection() {
    const float limit = 0.279f;  // Warm Up Mode's 30 %
    // The pressing cap at every speed: extending, standing, held or free.
    TEST_ASSERT_EQUAL_UINT16(170, select(model, limit, 560, 19.2f, false));
    // A stiffer supply needs less; no reading yet, no scaling.
    TEST_ASSERT_EQUAL_UINT16(140, select(model, limit, 560, 24.0f, false));
    TEST_ASSERT_EQUAL_UINT16(170, select(model, limit, 560, NAN, false));
    // Retracting, or the limit off: the drive's own value.
    TEST_ASSERT_EQUAL_UINT16(560, select(model, limit, 560, 19.2f, true));
    TEST_ASSERT_EQUAL_UINT16(560, select(model, NAN, 560, 19.2f, false));
    // The lowest setting still gets a cap that moves a carriage.
    TEST_ASSERT_EQUAL_UINT16(100, select(model, 0.03f, 560, 19.2f, false));
    // A limit above the drive's own value: the drive's own value.
    TEST_ASSERT_EQUAL_UINT16(560, select(model, 9.0f, 560, 19.2f, false));
}

void test_writer_spaces_writes_and_sends_what_matters_first() {
    Writer writer;
    // Nothing to do.
    TEST_ASSERT_FALSE(writer.due(0, 560, true, 0));
    TEST_ASSERT_FALSE(writer.due(560, 560, true, 0));
    // A change of two whole percent or more goes at once, up or down; so
    // does anything while the value is unknown.
    TEST_ASSERT_TRUE(writer.due(560, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(170, 560, false, 0));
    TEST_ASSERT_TRUE(writer.due(170, 0, false, 0));
    // A smaller one, the supply voltage drifting, waits unless it is urgent.
    TEST_ASSERT_FALSE(writer.due(160, 170, false, 0));
    TEST_ASSERT_FALSE(writer.due(180, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(150, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(190, 170, false, 0));
    TEST_ASSERT_TRUE(writer.due(160, 170, true, 0));
    writer.attempted(true, 100);
    TEST_ASSERT_EQUAL_UINT32(1, writer.writes());
    TEST_ASSERT_FALSE(writer.due(170, 300, true, 120));
    TEST_ASSERT_TRUE(writer.due(170, 300, true, 140));
}

void test_writer_backs_off_and_reports_a_drive_that_does_not_answer() {
    Writer writer;
    writer.attempted(false, 0);
    TEST_ASSERT_FALSE(writer.due(170, 560, true, 100));
    TEST_ASSERT_TRUE(writer.due(170, 560, true, 250));
    TEST_ASSERT_FALSE(writer.unreliable());
    writer.attempted(false, 250);
    writer.attempted(false, 500);
    TEST_ASSERT_TRUE(writer.unreliable());
    TEST_ASSERT_EQUAL_UINT8(3, writer.failures());
    writer.attempted(true, 750);
    TEST_ASSERT_FALSE(writer.unreliable());
    TEST_ASSERT_EQUAL_UINT32(1, writer.writes());
}

std::vector<uint8_t> capWrite(uint16_t value) {
    std::vector<uint8_t> frame(8);
    AimFrame::buildWriteSingle(frame.data(), 1, outputCapRegister, value);
    return frame;
}

void test_a_late_echo_of_our_own_write_is_recognised() {
    const auto request = capWrite(170);
    LateEcho late;
    // Nothing is expected: nothing matches.
    for (uint8_t byte : request) TEST_ASSERT_FALSE(late.push(byte, 0, AimFrame::crc16));
    late.expect(request.data(), 1000);
    // Line noise before the frame does not hide it.
    TEST_ASSERT_FALSE(late.push(0x00, 1050, AimFrame::crc16));
    for (size_t i = 0; i + 1 < request.size(); ++i)
        TEST_ASSERT_FALSE(late.push(request[i], 1050, AimFrame::crc16));
    TEST_ASSERT_TRUE(late.push(request.back(), 1051, AimFrame::crc16));
    // Once.
    for (uint8_t byte : request) TEST_ASSERT_FALSE(late.push(byte, 1060, AimFrame::crc16));
}

void test_a_late_echo_may_carry_the_value_the_drive_kept() {
    const auto request = capWrite(170);
    const auto reply = capWrite(560);  // not applied: answered with its own value
    LateEcho late;
    late.expect(request.data(), 0);
    bool seen = false;
    for (uint8_t byte : reply) seen = late.push(byte, 10, AimFrame::crc16);
    TEST_ASSERT_TRUE(seen);
}

void test_another_masters_write_is_not_taken_for_our_echo() {
    const auto request = capWrite(170);
    LateEcho late;
    late.expect(request.data(), 0);
    std::vector<uint8_t> other(8);
    AimFrame::buildWriteSingle(other.data(), 1, 1, 0);  // the guard's output-off
    for (uint8_t byte : other) TEST_ASSERT_FALSE(late.push(byte, 10, AimFrame::crc16));
    // A corrupted echo is not ours either.
    late.expect(request.data(), 20);
    auto broken = request;
    broken[5] ^= 0x01;
    for (uint8_t byte : broken) TEST_ASSERT_FALSE(late.push(byte, 30, AimFrame::crc16));
    // And it is not waited for forever.
    late.expect(request.data(), 100);
    bool seen = false;
    for (uint8_t byte : request) seen = late.push(byte, 100 + LateEcho::lifetimeMs + 1, AimFrame::crc16) || seen;
    TEST_ASSERT_FALSE(seen);
}

// The bus parser takes a register write it did not expect for another master
// and goes receive-only until reboot. The late echo is what tells them apart.
void test_the_bus_parser_sees_the_echo_on_the_same_byte() {
    const auto request = capWrite(170);
    ossm_hat::Decoder decoder;
    LateEcho late;
    late.expect(request.data(), 0);
    for (size_t i = 0; i < request.size(); ++i) {
        const bool ours = late.push(request[i], 5, AimFrame::crc16);
        const uint8_t events = decoder.push(request[i], 5);
        const bool external = events & ossm_hat::Decoder::ExternalRequest;
        TEST_ASSERT_EQUAL(i + 1 == request.size(), external);
        TEST_ASSERT_EQUAL(external, ours);
    }
}

void test_cap_writes_are_audited_as_their_own_kind() {
    ossm_hat::TxAudit audit;
    const auto request = capWrite(170);
    audit.accepted(request.data(), request.size(), request.size(), 42);
    const auto seen = audit.snapshot();
    TEST_ASSERT_EQUAL_UINT64(1, seen.controlWrites);
    TEST_ASSERT_EQUAL_UINT64(1, seen.outputCapWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.setupWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.modeWrites);
    TEST_ASSERT_EQUAL_UINT64(0, seen.outputEnables);
    TEST_ASSERT_EQUAL(static_cast<int>(OssmHatControlWriteType::OutputCap), static_cast<int>(seen.lastType));
    TEST_ASSERT_EQUAL_UINT16(0x18, seen.lastRegister);
    TEST_ASSERT_EQUAL_INT32(170, seen.lastValue);
}

void test_a_stopped_stroke_waits_as_long_as_the_pattern_would_have_run() {
    // 60 mm stroke at 20 mm/s and 200 mm/s2, stopped 10 mm short: the
    // pattern would be back at this point 1.0 s later (0.5 s out over
    // the last 10 mm at cruise and the slow-down, and as long back).
    const float whole = moveSeconds(60, 20, 200);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 3.1f, whole);
    const uint32_t wait = holdMilliseconds(10, 60, 20, 200);
    TEST_ASSERT_UINT32_WITHIN(5, static_cast<uint32_t>((moveSeconds(10, 20, 200) + whole -
                                                       moveSeconds(50, 20, 200)) * 1000), wait);
    TEST_ASSERT_TRUE(wait > 700 && wait < 1500);
    // Stopped right at the start: a whole stroke out and back.
    TEST_ASSERT_UINT32_WITHIN(5, 6200, holdMilliseconds(60, 60, 20, 200));
    // Nothing left: no wait. Direction and units do not matter.
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(0, 60, 20, 200));
    TEST_ASSERT_EQUAL_UINT32(holdMilliseconds(10, 60, 20, 200), holdMilliseconds(-10, -60, 20, 200));
    // Bounded, and safe on values that make no sense.
    TEST_ASSERT_EQUAL_UINT32(10000, holdMilliseconds(500, 500, 1, 1));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(10, 60, 0, 200));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(10, 60, 20, 0));
    TEST_ASSERT_EQUAL_UINT32(0, holdMilliseconds(NAN, 60, 20, 200));
}

void test_a_cap_that_outlived_a_restart_is_not_taken_for_the_drives_own_value() {
    // Restarted with the motor still powered: the register holds our cap.
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 170));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 50));
    // Nothing on record: what the drive reports.
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(0, 170));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(0, 560));
    // The drive was set higher since, or is as recorded: its value wins.
    TEST_ASSERT_EQUAL_UINT16(600, originalAtBoot(560, 600));
    TEST_ASSERT_EQUAL_UINT16(560, originalAtBoot(560, 560));
    // A lower value this firmware never writes (a stall time in the units
    // digit, or under the floor) is the drive's own.
    TEST_ASSERT_EQUAL_UINT16(405, originalAtBoot(560, 405));
    TEST_ASSERT_EQUAL_UINT16(40, originalAtBoot(560, 40));
    // A record that cannot be a cap is ignored.
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(20, 170));
    TEST_ASSERT_EQUAL_UINT16(170, originalAtBoot(9999, 170));
}

// A carriage on a servo: follows the command with the measured 17 ms of lag,
// stops at an obstacle, and its reading reaches the controller every 23 ms,
// 14 ms old.
struct Bench {
    Controller controller;
    uint32_t now = 1000;
    float commanded = 0;       // extension axis, mm
    float carriage = 0;
    float obstacle = 1e9f;
    float limitAmps = 0.279f;
    bool resting = false;
    uint16_t original = 560;
    uint32_t sequence = 0;
    uint32_t nextReadingAt = 1000;
    float readingMm = 0;
    uint32_t readingAt = 0;
    bool haveReading = false;
    float delayed[4] = {};     // 15 ms of history for the reading's age
    Controller::Output last;
    uint32_t holdYields = 0;
    uint32_t brakeYields = 0;
    uint16_t highestCap = 0;
    uint16_t lowestCap = UINT16_MAX;

    // Advance 5 ms with the command moving at `speed` (mm/s).
    void step(float speed, bool planned = false, float cruise = 0, float accel = 0, float remaining = 0) {
        now += 5;
        commanded += speed * 0.005f;
        carriage += (commanded - carriage) * (5.0f / 17.0f);
        if (carriage > obstacle) carriage = obstacle;
        for (int i = 3; i > 0; --i) delayed[i] = delayed[i - 1];
        delayed[0] = carriage;
        if (now >= nextReadingAt) {
            nextReadingAt = now + 23;
            ++sequence;
            readingMm = delayed[3];
            readingAt = now;
            haveReading = true;
        }
        Controller::Input in;
        in.nowMs = now;
        in.counterValid = true;
        in.commandedMm = commanded;
        in.extending = speed > 0;
        in.planned = planned;
        in.plannedSpeedMmS = cruise;
        in.plannedAccelMmS2 = accel;
        in.remainingMm = remaining;
        in.sampleValid = haveReading;
        in.sequence = sequence;
        in.sampledAtMs = readingAt;
        in.sampleAgeMs = 14;
        in.measuredMm = readingMm;
        in.volts = 19.2f;
        in.limitAmps = limitAmps;
        in.resting = resting;
        in.original = original;
        last = controller.tick(in);
        if (last.holdYield) ++holdYields;
        if (last.brakeYield) ++brakeYields;
        if (last.cap != 0) {
            if (last.cap > highestCap) highestCap = last.cap;
            if (last.cap < lowestCap) lowestCap = last.cap;
        }
    }

    void run(float speed, uint32_t ms) {
        for (uint32_t t = 0; t < ms; t += 5) step(speed);
    }
};

void test_a_slow_stroke_into_a_wall_presses_at_the_cap_and_waits() {
    Bench bench;
    bench.obstacle = 20.0f;
    // 20 mm/s outwards: free for a second, then against the wall.
    bench.run(20.0f, 1000);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(0, bench.holdYields);
    // The cap never left the pressing value: the first touch is limited.
    TEST_ASSERT_EQUAL_UINT16(170, bench.highestCap);
    TEST_ASSERT_EQUAL_UINT16(170, bench.lowestCap);
    uint32_t pressedAfter = 0;
    while (bench.holdYields == 0 && pressedAfter < 1000) {
        bench.step(20.0f);
        pressedAfter += 5;
    }
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.urgent);
    // The mode is told to stop feeding steps about 3 mm past the wall.
    TEST_ASSERT_EQUAL_UINT32(1, bench.holdYields);
    TEST_ASSERT_FLOAT_WITHIN(1.2f, 3.5f, bench.commanded - bench.obstacle);
    // It brakes and waits: no second yield, the cap stays where it is.
    bench.run(0.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(1, bench.holdYields);
    TEST_ASSERT_EQUAL_UINT16(170, bench.highestCap);
    // The pattern comes back: the press ends, then the drive's own cap.
    bool raisedWhilePressing = false;
    for (uint32_t t = 0; t < 600; t += 5) {
        bench.step(-20.0f);
        if (bench.last.pressing && bench.last.cap > 170) raisedWhilePressing = true;
    }
    TEST_ASSERT_FALSE(raisedWhilePressing);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.retracting);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
    // Turning round: down again at once, before the next push gets going.
    bench.run(0.0f, 30);
    TEST_ASSERT_EQUAL_UINT16(170, bench.last.cap);
    TEST_ASSERT_TRUE(bench.last.urgent);
    TEST_ASSERT_EQUAL_UINT32(1, bench.controller.holds());
}

void test_a_fast_free_stroke_keeps_the_pressing_cap_and_is_not_held() {
    Bench bench;
    // 0 to 200 mm/s at 2000 mm/s2, 300 ms of cruise, and down again.
    float speed = 0;
    while (speed < 200.0f) {
        speed += 10.0f;
        bench.step(speed, true, 200.0f, 2000.0f, 80.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    for (int i = 0; i < 60; ++i) {
        bench.step(200.0f, true, 200.0f, 2000.0f, 40.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    while (speed > 0) {
        speed -= 10.0f;
        bench.step(speed, true, 200.0f, 2000.0f, 5.0f);
        TEST_ASSERT_FALSE(bench.last.pressing);
    }
    bench.run(0.0f, 200);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(0, bench.holdYields);
    // The cap never rose with the speed.
    TEST_ASSERT_EQUAL_UINT16(170, bench.highestCap);
    TEST_ASSERT_EQUAL_UINT16(170, bench.lowestCap);
}

void test_a_fast_stroke_meets_a_wall_with_the_pressing_cap_already_in_force() {
    Bench bench;
    bench.obstacle = 30.0f;
    uint32_t afterContact = 0;
    bool contact = false;
    while (!bench.last.pressing && afterContact < 500) {
        bench.step(200.0f, true, 200.0f, 2000.0f, 60.0f);
        if (bench.carriage >= bench.obstacle) contact = true;
        if (contact) afterContact += 5;
    }
    // The cap was the pressing value before, at and after the contact.
    TEST_ASSERT_EQUAL_UINT16(170, bench.highestCap);
    TEST_ASSERT_EQUAL_UINT16(170, bench.last.cap);
    // The hold is recognised within a few readings of the contact.
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_TRUE(afterContact <= 120);
    TEST_ASSERT_TRUE(bench.last.urgent);
    TEST_ASSERT_TRUE(bench.holdYields >= 1);
}

void test_switching_the_limit_off_does_not_raise_the_cap_on_a_held_carriage() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    bench.limitAmps = NAN;
    bench.run(0.0f, 200);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(0, bench.last.cap);  // leave the drive as it is
    // Once the command has come back, the drive's own value.
    bench.run(-20.0f, 600);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
}

void test_when_play_ends_a_free_carriage_gets_the_drives_own_cap_back() {
    Bench bench;
    bench.run(20.0f, 500);
    bench.run(0.0f, 300);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_TRUE(bench.last.cap < 560);
    bench.resting = true;
    bench.run(0.0f, 50);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
    TEST_ASSERT_FALSE(bench.last.urgent);
}

void test_when_play_ends_a_held_carriage_keeps_its_cap_until_it_is_free() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    bench.run(0.0f, 200);
    TEST_ASSERT_TRUE(bench.last.pressing);
    bench.resting = true;
    bench.run(0.0f, 2000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(0, bench.last.cap);  // leave the drive as it is
    // Whatever held it is taken away: the carriage closes up on the command
    // at the pressing cap, and only then is the drive's own value asked for.
    bench.obstacle = 1e9f;
    bench.run(0.0f, 600);
    TEST_ASSERT_FALSE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT16(560, bench.last.cap);
}

void test_without_readings_nothing_is_held_and_nothing_is_raised() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    // The readings stop.
    Controller::Input in;
    in.nowMs = bench.now + 5;
    in.counterValid = true;
    in.commandedMm = bench.commanded;
    in.limitAmps = bench.limitAmps;
    in.original = bench.original;
    const auto out = bench.controller.tick(in);
    TEST_ASSERT_FALSE(out.pressing);
    TEST_ASSERT_FALSE(out.retracting);
    // The caller keeps its last request in this state (services/forceLimit.cpp);
    // what the controller offers is still not the drive's own value.
    TEST_ASSERT_TRUE(out.cap < 560);
}

void test_a_stream_far_ahead_is_told_to_brake_once() {
    Bench bench;
    bench.obstacle = 5.0f;
    bench.run(50.0f, 1500);
    TEST_ASSERT_TRUE(bench.last.pressing);
    TEST_ASSERT_EQUAL_UINT32(1, bench.brakeYields);
}

void test_the_counter_changing_frame_forgets_the_motion() {
    Bench bench;
    bench.obstacle = 10.0f;
    bench.run(20.0f, 1000);
    TEST_ASSERT_TRUE(bench.last.pressing);
    Controller::Input in;
    in.nowMs = bench.now + 5;
    in.counterValid = false;
    in.limitAmps = bench.limitAmps;
    in.original = bench.original;
    const auto out = bench.controller.tick(in);
    TEST_ASSERT_FALSE(out.pressing);
    TEST_ASSERT_EQUAL_UINT16(170, out.cap);
}

}  // namespace

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_press_cap_matches_the_measured_stall_currents);
    RUN_TEST(test_a_stiffer_supply_needs_less_output_for_the_same_push);
    RUN_TEST(test_the_cap_follows_the_settled_supply_not_each_reading);
    RUN_TEST(test_register_is_a_whole_percent_within_the_drives_own_value);
    RUN_TEST(test_a_short_move_peaks_below_its_cruise_speed);
    RUN_TEST(test_envelope_holds_the_peak_then_lets_it_go);
    RUN_TEST(test_envelope_counts_speeding_up_not_slowing_down);
    RUN_TEST(test_envelope_ignores_the_counter_being_set);
    RUN_TEST(test_a_planned_move_raises_the_envelope_before_it_gets_going);
    RUN_TEST(test_command_history_gives_the_position_at_a_readings_own_time);
    RUN_TEST(test_a_free_carriage_trailing_its_command_is_not_held);
    RUN_TEST(test_a_carriage_left_behind_and_not_moving_is_held_after_two_readings);
    RUN_TEST(test_one_slow_reading_between_fast_ones_is_not_held);
    RUN_TEST(test_a_motor_turning_round_far_behind_a_fast_pattern_is_not_held);
    RUN_TEST(test_a_bad_reading_neither_starts_nor_ends_a_press);
    RUN_TEST(test_a_stream_far_ahead_of_a_held_carriage_is_braked);
    RUN_TEST(test_retraction_gets_the_drives_own_cap_only_once_the_command_is_back);
    RUN_TEST(test_a_fast_pattern_keeps_the_pressing_cap_unless_the_carriage_is_held_in);
    RUN_TEST(test_a_carriage_that_is_only_late_is_not_held_in);
    RUN_TEST(test_cap_selection);
    RUN_TEST(test_writer_spaces_writes_and_sends_what_matters_first);
    RUN_TEST(test_writer_backs_off_and_reports_a_drive_that_does_not_answer);
    RUN_TEST(test_a_late_echo_of_our_own_write_is_recognised);
    RUN_TEST(test_a_late_echo_may_carry_the_value_the_drive_kept);
    RUN_TEST(test_another_masters_write_is_not_taken_for_our_echo);
    RUN_TEST(test_the_bus_parser_sees_the_echo_on_the_same_byte);
    RUN_TEST(test_cap_writes_are_audited_as_their_own_kind);
    RUN_TEST(test_a_stopped_stroke_waits_as_long_as_the_pattern_would_have_run);
    RUN_TEST(test_a_cap_that_outlived_a_restart_is_not_taken_for_the_drives_own_value);
    RUN_TEST(test_a_slow_stroke_into_a_wall_presses_at_the_cap_and_waits);
    RUN_TEST(test_a_fast_free_stroke_keeps_the_pressing_cap_and_is_not_held);
    RUN_TEST(test_a_fast_stroke_meets_a_wall_with_the_pressing_cap_already_in_force);
    RUN_TEST(test_switching_the_limit_off_does_not_raise_the_cap_on_a_held_carriage);
    RUN_TEST(test_when_play_ends_a_free_carriage_gets_the_drives_own_cap_back);
    RUN_TEST(test_when_play_ends_a_held_carriage_keeps_its_cap_until_it_is_free);
    RUN_TEST(test_without_readings_nothing_is_held_and_nothing_is_raised);
    RUN_TEST(test_a_stream_far_ahead_is_told_to_brake_once);
    RUN_TEST(test_the_counter_changing_frame_forgets_the_motion);
    return UNITY_END();
}
