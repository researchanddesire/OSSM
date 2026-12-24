// The answers RAD BLE gives about the HAT's features (hat_answers_json.h):
// each of them at its longest fits into one answer, and an alarm comes with
// its words.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>

#include "hat_answers_json.h"
#include "ossm/find_depth/find_depth.h"
#include "ossm/pressure_hold/pressure_hold.h"
#include "ossm/teach/teach.h"
#include "services/driveGuard.h"
#include "services/forceLimit.h"
#include "services/stiffness.h"
#include "unity.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr uint32_t counter = UINT32_MAX;
// Eleven characters as it is, seven as an answer gives it.
constexpr float farMm = -112.345678f;

// The value whose name is the longest.
template <typename Value>
Value longest(const char *(*name)(Value)) {
    Value found{};
    for (unsigned i = 0; i < 32; ++i) {
        const auto value = static_cast<Value>(i);
        if (strlen(name(value)) > strlen(name(found))) found = value;
    }
    return found;
}

std::string text(const JsonDocument &answer) {
    std::string out;
    serializeJson(answer, out);
    return out;
}

// As rad_ble.cpp sends it: the path belongs to the answer, and the envelope
// has the state's name twice.
void assertFits(JsonDocument &answer, const char *path) {
    answer["path"] = path;
    const std::string sent = text(answer);
    TEST_ASSERT_LESS_OR_EQUAL_UINT_MESSAGE(hat_answers::mostBytes, sent.size(), sent.c_str());
    JsonDocument envelope;
    envelope["v"] = 1;
    envelope["id"] = UINT32_MAX;
    envelope["stage"] = "completed";
    envelope["ok"] = true;
    envelope["code"] = "ok";
    envelope["stateBefore"] = "simplePenetration.preflight";
    envelope["stateAfter"] = "simplePenetration.preflight";
    envelope["result"] = answer;
    TEST_ASSERT_LESS_OR_EQUAL_UINT_MESSAGE(509, measureJson(envelope), sent.c_str());
}

// The services' own status structs, every figure at its longest.
forceLimit::Status longForce() {
    forceLimit::Status s;
    s.available = false;
    s.percent = 100;
    s.ceilingAmps = 11.2345678f;
    s.amps = 10.5123456f;
    s.speedScale = 0;
    s.inMotor = s.pressing = false;
    s.capPercent = 21.7000008f;
    s.ownCapPercent = 60.1234567f;
    s.floorPercent = 15.1234567f;
    s.lagMm = farMm;
    s.pushNewtons = 1123.45678f;
    s.yields = s.holds = s.capWrites = s.capFailures = counter;
    return s;
}

driveGuard::Status longHealth(uint16_t alarm) {
    driveGuard::Status s;
    s.available = s.lowSupply = false;
    s.temperatureC = 100.123456f;
    s.peakC = 100.654321f;
    s.settledVolts = 23.3123456f;
    s.peakVolts = 24.1123456f;
    s.maxPeakVolts = 26.5123456f;
    s.alarm = alarm;
    s.alarms = counter;
    s.thermal = longest(drive_guard::thermalName);
    s.notice = longest(drive_guard::noticeId);
    s.thermalSpeedShare = s.accelShare = 0.654321f;
    s.capPercent = 100;
    s.supplyTopMmS = 1072.34567f;
    s.ceilingMmS = 1000.45678f;
    return s;
}

stiffness::Status longStiffness() {
    stiffness::Status s;
    s.percent = 100;
    s.own = s.applied = {UINT16_MAX, UINT16_MAX, UINT16_MAX};
    s.lagScale = 12.3456789f;
    return s;
}

pressure_hold::Status longHold() {
    pressure_hold::Status s;
    s.phase = longest<pressure_hold::Phase>(pressure_hold::phaseName);
    s.lastRetract = longest(pressure_hold::retractName);
    s.keeper = longest(pressure_hold::stallKeeperName);
    s.pressure = s.swing = 45.6789012f;
    s.pastMm = 12.3456789f;
    s.motion = {longest(pressure_hold::motionName), 12.3456789f};
    s.capPercent = 21.2345678f;
    s.capRegister = s.capKnown = UINT16_MAX;
    s.contactMm = farMm;
    s.forcePercent = 100;
    s.holdMs = counter;
    return s;
}

teach::Status longTeach() {
    teach::Status s;
    s.phase = longest<teach::Phase>(teach::phaseName);
    s.method = longest(teach::methodName);
    s.stopCause = longest(teach::stopCauseName);
    s.outcome = longest(teach::outcomeName);
    s.capKnown = UINT16_MAX;
    s.recordedMs = s.periodMs = 9999999;  // a minute at most
    s.outOfRange = 999999;
    s.measuredMm = farMm;
    s.depthPercent = s.strokePercent = 45.6789012f;
    s.rmsErrorMm = s.maxErrorMm = 12.3456789f;
    return s;
}

find_depth::Status longDepth() {
    find_depth::Status s;
    s.phase = longest<auto_depth::Phase>(auto_depth::phaseName);
    s.lastAbort = longest(auto_depth::abortName);
    s.contactCause = longest(pressure_hold::contactCauseName);
    s.contactMm = s.depthMm = farMm;
    s.marginMm = 12.3456789f;
    s.strokeEnginePercent = s.streamingPercent = 45.6789012f;
    s.touches = counter;
    return s;
}

}  // namespace

void test_force_limit_fits_while_the_motor_presses() {
    JsonDocument answer;
    hat_answers::forceLimit(answer, longForce(), 100);
    TEST_ASSERT_EQUAL_FLOAT(21.7f, answer["capPercent"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(10.512f, answer["motorAmps"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(-112.35f, answer["lagMm"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(1123.5f, answer["pushNewtons"].as<float>());
    assertFits(answer, "motion.forceLimit");
}

void test_force_limit_keeps_what_the_hat_check_reads() {
    // R&D Ops checks a HAT at a limit of 10 %, which lies at a few
    // hundredths of an ampere: the thousandths have to stay.
    forceLimit::Status force;
    force.percent = 10;
    force.available = force.inMotor = force.pressing = true;
    force.ceilingAmps = 0.0584f;
    force.amps = 0.0216f;
    force.holds = 3;
    force.yields = 1;
    JsonDocument answer;
    hat_answers::forceLimit(answer, force, 37);
    TEST_ASSERT_EQUAL_INT(10, answer["value"].as<int>());
    TEST_ASSERT_TRUE(answer["available"].as<bool>());
    TEST_ASSERT_TRUE(answer["inMotor"].as<bool>());
    TEST_ASSERT_TRUE(answer["pressing"].as<bool>());
    TEST_ASSERT_EQUAL_FLOAT(0.058f, answer["ceilingAmps"].as<float>());
    TEST_ASSERT_EQUAL_FLOAT(0.022f, answer["motorAmps"].as<float>());
    TEST_ASSERT_EQUAL_UINT(3, answer["holds"].as<unsigned>());
    TEST_ASSERT_EQUAL_UINT(1, answer["yields"].as<unsigned>());
    TEST_ASSERT_EQUAL_INT(37, answer["load"].as<int>());
}

void test_motor_health_fits_with_and_without_an_alarm() {
    unsigned halts = 0;
    for (unsigned code = 0; code < 256; ++code) {
        JsonDocument answer;
        hat_answers::motorHealth(answer, longHealth(static_cast<uint16_t>(code)));
        const auto alarm = drive_guard::describeAlarm(static_cast<uint16_t>(code));
        const bool halt = alarm.kind == drive_guard::AlarmKind::Halt;
        halts += halt;
        TEST_ASSERT_EQUAL_UINT(code, answer["alarm"].as<unsigned>());
        TEST_ASSERT_EQUAL_STRING(alarm.id, answer["alarmId"].as<const char *>());
        TEST_ASSERT_EQUAL_FLOAT(100.1f, answer["temperatureC"].as<float>());
        TEST_ASSERT_EQUAL_FLOAT(23.3f, answer["supplyVolts"].as<float>());
        // The words come with an alarm that stops the motor; the guard's own
        // figures come without one, also while only the battery is flat.
        TEST_ASSERT_EQUAL(halt, answer["alarmTitle"].is<const char *>());
        TEST_ASSERT_EQUAL(halt, answer["alarmMessage"].is<const char *>());
        TEST_ASSERT_EQUAL(halt, answer["alarmRecovery"].is<const char *>());
        TEST_ASSERT_EQUAL(!halt, answer["ceilingMmS"].is<float>());
        TEST_ASSERT_EQUAL(!halt, answer["capPercent"].is<int>());
        if (halt) TEST_ASSERT_EQUAL_STRING(alarm.recovery, answer["alarmRecovery"].as<const char *>());
        assertFits(answer, "motor.health");
    }
    TEST_ASSERT_EQUAL_UINT(254, halts);
}

void test_the_modes_on_trial_fit() {
    JsonDocument gains, hold, taught, depth;
    hat_answers::stiffness(gains, longStiffness());
    assertFits(gains, "motion.stiffness");
    hat_answers::pressureHold(hold, longHold());
    assertFits(hold, "motion.pressureHold");
    hat_answers::teachByHand(taught, longTeach());
    assertFits(taught, "motion.teach");
    hat_answers::findDepth(depth, longDepth());
    TEST_ASSERT_TRUE(depth["found"].as<bool>());
    assertFits(depth, "motion.findDepth");
}

void test_a_reading_that_is_missing() {
    // Not a number is null in JSON; a place that is not known is left out.
    forceLimit::Status force;
    force.amps = NAN;
    JsonDocument limit;
    hat_answers::forceLimit(limit, force, 0);
    TEST_ASSERT_TRUE(text(limit).find("\"motorAmps\":null") != std::string::npos);
    JsonDocument depth;
    hat_answers::findDepth(depth, find_depth::Status{});
    TEST_ASSERT_FALSE(depth["found"].as<bool>());
    TEST_ASSERT_TRUE(depth["contactMm"].isUnbound());
    TEST_ASSERT_TRUE(depth["depthMm"].isUnbound());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_force_limit_fits_while_the_motor_presses);
    RUN_TEST(test_force_limit_keeps_what_the_hat_check_reads);
    RUN_TEST(test_motor_health_fits_with_and_without_an_alarm);
    RUN_TEST(test_the_modes_on_trial_fit);
    RUN_TEST(test_a_reading_that_is_missing);
    return UNITY_END();
}
