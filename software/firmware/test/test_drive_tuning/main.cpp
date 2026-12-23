#include <unity.h>

#include <cstdint>
#include <cstring>

#include "drive_tuning_logic.h"

void setUp() {}
void tearDown() {}

using namespace drive_tuning;

namespace {

// A full read (registers 0x00 to 0x19) with the given values.
void frameWith(uint8_t frame[configFrameBytes], uint16_t reg, uint16_t value) {
    frame[3 + 2 * reg] = static_cast<uint8_t>(value >> 8);
    frame[4 + 2 * reg] = static_cast<uint8_t>(value & 0xFF);
}

}  // namespace

void test_only_the_tuning_registers_are_ever_writable() {
    const uint16_t allowed[] = {0x03, 0x05, 0x06, 0x07, 0x18, 0x01};
    for (uint16_t reg : allowed) TEST_ASSERT_TRUE(tunable(reg));
    // Save to EEPROM, control mode, factory internals, gear, direction,
    // power-up homing, address and positions: never. (0x01, the output
    // enable, is only ever switched off: see the test below.)
    const uint16_t never[] = {0x00, 0x02, 0x04, 0x08, 0x09, 0x0A, 0x0B,
                              0x0C, 0x0D, 0x14, 0x15, 0x16, 0x17, 0x19};
    for (uint16_t reg : never) {
        TEST_ASSERT_FALSE(tunable(reg));
        TEST_ASSERT_EQUAL_UINT16(0, shape(reg, 100, 100));
        TEST_ASSERT_FALSE(writable(reg, 100, 100));
        TEST_ASSERT_FALSE(originalUsable(reg, 100));
    }
}

void test_a_mask_names_its_register_wherever_that_is_in_the_list() {
    const uint8_t lab = (1u << tuningRegisterCount) - 1;  // what a bench test may ask for (driveTuning::allRegisters)
    uint8_t all = 0;
    for (uint16_t reg : registers) {
        const uint8_t mask = maskOf(reg);
        TEST_ASSERT_EQUAL_HEX16(reg, registers[__builtin_ctz(mask)]);
        TEST_ASSERT_EQUAL_HEX8(0, all & mask);
        all |= mask;
        // Everything but the output enable is open to a bench test.
        TEST_ASSERT_EQUAL(reg != outputEnableRegister, (mask & lab) == mask);
    }
    // The stall test's session is about 0x18 and nothing else.
    TEST_ASSERT_EQUAL_HEX16(0x18, registers[__builtin_ctz(maskOf(outputCapRegister))]);
    TEST_ASSERT_EQUAL_HEX8(0, maskOf(0x02));
}

void test_gains_keep_the_parity_of_the_drives_own_value() {
    // 0x05's parity picks the STEP edge, 0x07's the alarm output's polarity.
    TEST_ASSERT_EQUAL_UINT16(1001, shape(speedGainRegister, 1000, 2001));
    TEST_ASSERT_EQUAL_UINT16(1000, shape(speedGainRegister, 1000, 2000));
    TEST_ASSERT_EQUAL_UINT16(1001, shape(speedGainRegister, 1001, 2001));
    TEST_ASSERT_EQUAL_UINT16(1000, shape(speedGainRegister, 1001, 2000));
    TEST_ASSERT_EQUAL_UINT16(3001, shape(positionGainRegister, 3000, 1235));
    // At the top of the range an odd value stays odd by going down.
    TEST_ASSERT_EQUAL_UINT16(29999, shape(positionGainRegister, 40000, 1235));
    TEST_ASSERT_EQUAL_UINT16(30000, shape(positionGainRegister, 40000, 1234));
    TEST_ASSERT_EQUAL_UINT16(61, shape(positionGainRegister, 0, 1235));
    // The integral time has no side effect in its low digit.
    TEST_ASSERT_EQUAL_UINT16(51, shape(speedIntegralRegister, 51, 100));
}

void test_the_output_cap_never_gets_a_stall_alarm() {
    // Units digit = stall alarm seconds: always 0 (project decision).
    TEST_ASSERT_EQUAL_UINT16(310, shape(outputCapRegister, 315, 560));
    TEST_ASSERT_EQUAL_UINT16(600, shape(outputCapRegister, 609, 560));
    TEST_ASSERT_EQUAL_UINT16(10, shape(outputCapRegister, 10, 560));
    TEST_ASSERT_TRUE(writable(outputCapRegister, 300, 560));
    TEST_ASSERT_FALSE(writable(outputCapRegister, 305, 560));
    // The drive's own value goes back exactly as read, digit and all.
    TEST_ASSERT_TRUE(originalUsable(outputCapRegister, 565));
}

void test_values_are_clamped_to_the_safe_ranges() {
    TEST_ASSERT_EQUAL_UINT16(100, shape(accelerationRegister, 0, 20000));
    TEST_ASSERT_EQUAL_UINT16(60098, shape(accelerationRegister, 70000, 20000));
    TEST_ASSERT_EQUAL_UINT16(2, shape(speedIntegralRegister, -5, 100));
    TEST_ASSERT_EQUAL_UINT16(0, shape(speedGainRegister, -5, 3000));
    TEST_ASSERT_EQUAL_UINT16(0, shape(outputCapRegister, 5, 560));
    TEST_ASSERT_EQUAL_UINT16(2000, shape(speedIntegralRegister, 9000, 100));
    TEST_ASSERT_FALSE(writable(speedIntegralRegister, 1, 100));
    TEST_ASSERT_FALSE(writable(speedGainRegister, 1000, 2001));  // parity changed
    TEST_ASSERT_TRUE(writable(speedGainRegister, 1001, 2001));
}

void test_full_read_decodes_registers_and_following_error() {
    uint8_t frame[configFrameBytes] = {};
    frameWith(frame, 0x07, 1235);
    frameWith(frame, 0x18, 560);
    // -7 counts: low word 0xFFF9 first, then 0xFFFF.
    frameWith(frame, 0x0C, 0xFFF9);
    frameWith(frame, 0x0D, 0xFFFF);
    TEST_ASSERT_EQUAL_UINT16(1235, fromFrame(frame, 0x07));
    TEST_ASSERT_EQUAL_UINT16(560, fromFrame(frame, 0x18));
    TEST_ASSERT_EQUAL_INT32(-7, followingErrorCounts(frame));
    frameWith(frame, 0x0C, 0x0000);
    frameWith(frame, 0x0D, 0x0001);
    TEST_ASSERT_EQUAL_INT32(65536, followingErrorCounts(frame));
}

void test_the_nvs_record_round_trips_and_refuses_damage() {
    Record record;
    record.set(indexOf(0x05), 2001);
    record.set(indexOf(0x18), 560);
    uint8_t bytes[recordBytes];
    encode(record, bytes);
    Record back;
    TEST_ASSERT_TRUE(decode(bytes, sizeof(bytes), back));
    TEST_ASSERT_TRUE(back.has(indexOf(0x05)));
    TEST_ASSERT_TRUE(back.has(indexOf(0x18)));
    TEST_ASSERT_FALSE(back.has(indexOf(0x07)));
    TEST_ASSERT_EQUAL_UINT16(2001, back.values[indexOf(0x05)]);
    TEST_ASSERT_EQUAL_UINT16(560, back.values[indexOf(0x18)]);
    // A flipped bit, a short blob, another version: nothing is written back.
    uint8_t damaged[recordBytes];
    std::memcpy(damaged, bytes, sizeof(bytes));
    damaged[4] ^= 0x01;
    TEST_ASSERT_FALSE(decode(damaged, sizeof(damaged), back));
    TEST_ASSERT_FALSE(back.any());
    TEST_ASSERT_FALSE(decode(bytes, sizeof(bytes) - 1, back));
    std::memcpy(damaged, bytes, sizeof(bytes));
    damaged[1] = 3;
    TEST_ASSERT_FALSE(decode(damaged, sizeof(damaged), back));
    // A value that cannot be the drive's own is refused even with a good CRC.
    Record bad;
    bad.set(indexOf(0x07), 5);
    encode(bad, bytes);
    TEST_ASSERT_FALSE(decode(bytes, sizeof(bytes), back));
}

// Teach by hand switches the drive's output off (0x01 = 0) and puts the
// drive's own value back exactly; nothing else is ever written there.
// 0x01's upper bits are status (bench: 7 shipped, 15 with ENA high just
// after a flash, 6 after a 0 write): only bit 0 is compared or written back.
void test_only_bit_0_of_the_output_enable_counts() {
    TEST_ASSERT_TRUE(holds(outputEnableRegister, 6, 0));
    TEST_ASSERT_TRUE(holds(outputEnableRegister, 15, 7));
    TEST_ASSERT_TRUE(holds(outputEnableRegister, 7, 1));
    TEST_ASSERT_FALSE(holds(outputEnableRegister, 7, 0));
    TEST_ASSERT_FALSE(holds(outputEnableRegister, 6, 1));
    TEST_ASSERT_EQUAL(1, restoreValue(outputEnableRegister, 15));
    TEST_ASSERT_EQUAL(1, restoreValue(outputEnableRegister, 7));
    TEST_ASSERT_TRUE(originalUsable(outputEnableRegister, restoreValue(outputEnableRegister, 7)));
    // Every other register compares and restores exactly.
    TEST_ASSERT_FALSE(holds(outputCapRegister, 601, 600));
    TEST_ASSERT_EQUAL(3001, restoreValue(speedGainRegister, 3001));
}

void test_the_output_enable_is_only_ever_switched_off_and_put_back() {
    TEST_ASSERT_TRUE(tunable(outputEnableRegister));
    TEST_ASSERT_EQUAL(registerCount - 1, static_cast<size_t>(indexOf(outputEnableRegister)));
    // Whatever is asked for, the setting is 0.
    TEST_ASSERT_EQUAL_UINT16(0, shape(outputEnableRegister, 1, 7));
    TEST_ASSERT_EQUAL_UINT16(0, shape(outputEnableRegister, 7, 7));
    TEST_ASSERT_TRUE(writable(outputEnableRegister, 0, 7));
    TEST_ASSERT_FALSE(writable(outputEnableRegister, 1, 7));
    TEST_ASSERT_FALSE(writable(outputEnableRegister, 7, 6));
    // Only an enabled output is a value to put back.
    TEST_ASSERT_TRUE(originalUsable(outputEnableRegister, 7));
    TEST_ASSERT_TRUE(originalUsable(outputEnableRegister, 1));
    TEST_ASSERT_FALSE(originalUsable(outputEnableRegister, 0));
    TEST_ASSERT_FALSE(originalUsable(outputEnableRegister, 6));
    TEST_ASSERT_FALSE(originalUsable(outputEnableRegister, 0x101));
    // The registers that are never written stay that way.
    TEST_ASSERT_FALSE(tunable(0x00));
    TEST_ASSERT_FALSE(tunable(0x14));
    TEST_ASSERT_FALSE(tunable(0x16));
    TEST_ASSERT_FALSE(tunable(0x19));
}

// A record that firmware before 0x01 stored (version 1, five registers) is
// still put back after a restart into this firmware.
void test_a_version_1_record_is_still_read() {
    uint8_t old[recordBytes1] = {recordMagic, recordVersion1, 0};
    old[2] = static_cast<uint8_t>(1u << indexOf(0x06));
    old[3 + 2 * indexOf(0x06)] = 0x00;
    old[4 + 2 * indexOf(0x06)] = 0x0A;  // 10 ms
    old[recordBytes1 - 1] = recordChecksum(old, recordBytes1 - 1);
    Record back;
    TEST_ASSERT_TRUE(decode(old, sizeof(old), back));
    TEST_ASSERT_TRUE(back.has(indexOf(0x06)));
    TEST_ASSERT_EQUAL_UINT16(10, back.values[indexOf(0x06)]);
    TEST_ASSERT_FALSE(back.has(indexOf(outputEnableRegister)));
    // A version 1 record cannot claim the sixth register.
    old[2] = static_cast<uint8_t>(1u << 5);
    old[recordBytes1 - 1] = recordChecksum(old, recordBytes1 - 1);
    TEST_ASSERT_FALSE(decode(old, sizeof(old), back));
    // The output enable round-trips in a version 2 record.
    Record record;
    record.set(indexOf(outputEnableRegister), 7);
    uint8_t bytes[recordBytes];
    encode(record, bytes);
    TEST_ASSERT_TRUE(decode(bytes, sizeof(bytes), back));
    TEST_ASSERT_EQUAL_UINT16(7, back.values[indexOf(outputEnableRegister)]);
}

void test_sweeps_bracket_the_drives_own_value() {
    uint16_t values[maxSweep];
    size_t count = sweep(positionGainRegister, 1235, values);
    TEST_ASSERT_EQUAL(5, count);
    // Half to double, ascending, parity kept, own value included.
    TEST_ASSERT_EQUAL_UINT16(619, values[0]);
    TEST_ASSERT_EQUAL_UINT16(1235, values[2]);
    TEST_ASSERT_EQUAL_UINT16(2471, values[4]);
    for (size_t i = 0; i < count; ++i) TEST_ASSERT_EQUAL(1, values[i] % 2);
    for (size_t i = 1; i < count; ++i) TEST_ASSERT_TRUE(values[i - 1] < values[i]);

    count = sweep(speedIntegralRegister, 800, values);
    TEST_ASSERT_EQUAL(4, count);
    TEST_ASSERT_EQUAL_UINT16(400, values[0]);
    TEST_ASSERT_EQUAL_UINT16(2000, values[3]);  // 4x clamped

    // Clamping collapses repeats: an integral time already at 2000.
    count = sweep(speedIntegralRegister, 2000, values);
    TEST_ASSERT_EQUAL(2, count);

    count = sweep(outputCapRegister, 560, values);
    TEST_ASSERT_EQUAL(6, count);
    TEST_ASSERT_EQUAL_UINT16(150, values[0]);
    TEST_ASSERT_EQUAL_UINT16(560, values[5]);
    for (size_t i = 0; i < count; ++i) TEST_ASSERT_EQUAL(0, values[i] % 10);

    TEST_ASSERT_EQUAL(0, sweep(0x14, 1, values));
}

void test_presets_soften_and_stiffen_around_the_drives_gains() {
    const Gains own{2001, 800, 1235};
    const Gains soft = presetGains(Preset::Soft, own);
    const Gains stock = presetGains(Preset::Stock, own);
    const Gains stiff = presetGains(Preset::Stiff, own);
    TEST_ASSERT_EQUAL_UINT16(own.speedGain, stock.speedGain);
    TEST_ASSERT_EQUAL_UINT16(own.speedIntegral, stock.speedIntegral);
    TEST_ASSERT_EQUAL_UINT16(own.positionGain, stock.positionGain);
    TEST_ASSERT_TRUE(soft.speedGain < own.speedGain && soft.positionGain < own.positionGain);
    TEST_ASSERT_TRUE(soft.speedIntegral > own.speedIntegral);
    TEST_ASSERT_TRUE(stiff.speedGain > own.speedGain && stiff.positionGain > own.positionGain);
    TEST_ASSERT_TRUE(stiff.speedIntegral < own.speedIntegral);
    TEST_ASSERT_EQUAL(1, soft.speedGain % 2);
    TEST_ASSERT_EQUAL(1, stiff.positionGain % 2);
}

void test_a_step_reports_lag_overshoot_and_settling() {
    StepAnalyzer step(0.1f, 100);
    step.start(20.0f, 50.0f, 0);
    // On the way out the carriage trails by up to 2 mm.
    step.sample(10, 25.0f, 24.0f, 0.5f);
    step.sample(20, 40.0f, 38.0f, 1.2f);
    step.sample(30, 50.0f, 48.5f, 0.8f);
    step.commandDone(30);
    // Past the end by 0.4 mm, back short, then within 0.1 mm for good.
    step.sample(40, 50.0f, 50.4f, 0.3f);
    step.sample(50, 50.0f, 49.8f, 0.2f);
    step.sample(60, 50.0f, 50.05f, 0.1f);
    TEST_ASSERT_FALSE(step.settled());
    for (uint32_t t = 70; t <= 200; t += 10) step.sample(t, 50.0f, 50.02f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, step.peakLagMm());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.4f, step.overshootMm());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.2f, step.peakAmps());
    TEST_ASSERT_TRUE(step.settled());
    TEST_ASSERT_EQUAL_UINT32(20, step.settleMs());  // last outside at 50 ms
    TEST_ASSERT_EQUAL_UINT32(1, step.crossings());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, -0.02f, step.finalErrorMm());
    TEST_ASSERT_EQUAL_UINT32(30, step.moveMs());
}

void test_a_step_inwards_measures_along_its_own_direction() {
    StepAnalyzer step(0.1f, 100);
    step.start(50.0f, 20.0f, 0);
    step.sample(10, 30.0f, 31.5f, 0.5f);
    step.commandDone(20);
    step.sample(30, 20.0f, 19.7f, 0.2f);  // 0.3 mm past the end inwards
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.5f, step.peakLagMm());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.3f, step.overshootMm());
}

void test_a_push_reports_how_far_the_carriage_gave() {
    PushAnalyzer push;
    push.start(40.0f);
    push.sample(40.0f, 0.1f);
    push.sample(41.5f, 0.9f);
    push.sample(38.0f, 1.4f);  // the furthest, the other way
    push.sample(40.05f, 0.1f);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 2.0f, push.peakMm());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.4f, push.ampsAtPeak());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.7f, push.stiffnessAPerMm());
}

void test_abort_limits_stop_a_runaway_step() {
    AbortLimits limits;
    TEST_ASSERT_FALSE(shouldAbort(limits, 2.0f, 1.0f, 0));
    TEST_ASSERT_FALSE(shouldAbort(limits, 2.0f, 1.0f, 0x10));  // battery warning only
    TEST_ASSERT_TRUE(shouldAbort(limits, 2.0f, 1.0f, 0x12));
    TEST_ASSERT_TRUE(shouldAbort(limits, -16.0f, 1.0f, 0));
    TEST_ASSERT_TRUE(shouldAbort(limits, 1.0f, 3.5f, 0));
}

void test_live_dials_cover_the_whole_register_range() {
    // 0x07 own odd: odd values from 61 to 29999 in steps of 2.
    LiveDial dial = liveDial(positionGainRegister, 1235, 1235);
    TEST_ASSERT_EQUAL_UINT16(61, liveValue(positionGainRegister, dial.minimum, 1235));
    TEST_ASSERT_EQUAL_UINT16(29999, liveValue(positionGainRegister, dial.maximum, 1235));
    TEST_ASSERT_EQUAL_UINT16(1235, liveValue(positionGainRegister, dial.at, 1235));
    TEST_ASSERT_EQUAL_UINT16(1237, liveValue(positionGainRegister, dial.at + 1, 1235));
    // 0x05 own even: 0 to 10000.
    dial = liveDial(speedGainRegister, 3000, 3000);
    TEST_ASSERT_EQUAL_UINT16(0, liveValue(speedGainRegister, dial.minimum, 3000));
    TEST_ASSERT_EQUAL_UINT16(10000, liveValue(speedGainRegister, dial.maximum, 3000));
    // 0x06: 2 to 2000 in 1 ms steps.
    dial = liveDial(speedIntegralRegister, 10, 10);
    TEST_ASSERT_EQUAL_UINT16(2, liveValue(speedIntegralRegister, dial.minimum, 10));
    TEST_ASSERT_EQUAL_UINT16(2000, liveValue(speedIntegralRegister, dial.maximum, 10));
    TEST_ASSERT_EQUAL_UINT16(11, liveValue(speedIntegralRegister, dial.at + 1, 10));
    // 0x18: 0 to 600 in whole percent, units digit always 0.
    dial = liveDial(outputCapRegister, 560, 560);
    TEST_ASSERT_EQUAL_UINT16(0, liveValue(outputCapRegister, dial.minimum, 560));
    TEST_ASSERT_EQUAL_UINT16(600, liveValue(outputCapRegister, dial.maximum, 560));
    TEST_ASSERT_EQUAL_UINT16(570, liveValue(outputCapRegister, dial.at + 1, 560));
}

void test_command_history_lines_a_reading_up_with_its_command() {
    CommandHistory history;
    float depth = 0;
    TEST_ASSERT_FALSE(history.at(100, depth));
    history.add(100, 10.0f);
    history.add(110, 13.0f);
    history.add(120, 16.0f);
    TEST_ASSERT_TRUE(history.at(115, depth));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 14.5f, depth);
    TEST_ASSERT_TRUE(history.at(130, depth));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 16.0f, depth);
    TEST_ASSERT_FALSE(history.at(90, depth));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_tuning_registers_are_ever_writable);
    RUN_TEST(test_a_mask_names_its_register_wherever_that_is_in_the_list);
    RUN_TEST(test_gains_keep_the_parity_of_the_drives_own_value);
    RUN_TEST(test_the_output_cap_never_gets_a_stall_alarm);
    RUN_TEST(test_values_are_clamped_to_the_safe_ranges);
    RUN_TEST(test_full_read_decodes_registers_and_following_error);
    RUN_TEST(test_the_nvs_record_round_trips_and_refuses_damage);
    RUN_TEST(test_the_output_enable_is_only_ever_switched_off_and_put_back);
    RUN_TEST(test_a_version_1_record_is_still_read);
    RUN_TEST(test_only_bit_0_of_the_output_enable_counts);
    RUN_TEST(test_sweeps_bracket_the_drives_own_value);
    RUN_TEST(test_presets_soften_and_stiffen_around_the_drives_gains);
    RUN_TEST(test_a_step_reports_lag_overshoot_and_settling);
    RUN_TEST(test_a_step_inwards_measures_along_its_own_direction);
    RUN_TEST(test_a_push_reports_how_far_the_carriage_gave);
    RUN_TEST(test_abort_limits_stop_a_runaway_step);
    RUN_TEST(test_live_dials_cover_the_whole_register_range);
    RUN_TEST(test_command_history_lines_a_reading_up_with_its_command);
    return UNITY_END();
}
