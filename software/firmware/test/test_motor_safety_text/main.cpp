#include <unity.h>

#include <algorithm>
#include <cstring>
#include <set>
#include <string>

#include "motor_safety_text.h"

using motor_safety_text::Homing;
using step_dir_interlock::Fault;
using step_dir_interlock::State;

void setUp() {}
void tearDown() {}

namespace {

const Fault FAULTS[] = {Fault::TelemetryStale, Fault::MonitorNotRunning, Fault::DriveNotStepDir};
const State STATES[] = {State::NoHat, State::HatMissing, State::Ready, State::MonitorSilent,
                        State::DriveNotStepDir};
const Homing HOMING[] = {Homing::SupplyTooWeak, Homing::SettingsNotReset, Homing::ForceCapNotReset,
                         Homing::HatAppeared, Homing::NoReference, Homing::Pressing,
                         Homing::NoStopFound};
// The alarms the servo's manual names that stop it, and one it does not.
const uint16_t ALARMS[] = {0x12, 0x14, 0x15, 0x2A};

std::string alarmText(uint16_t alarm) {
    char text[motor_safety_text::alarmTextSize];
    motor_safety_text::forAlarm(alarm, text, sizeof(text));
    return text;
}

std::string offerFor(const char *text) {
    char offer[motor_safety_text::offerTextSize];
    motor_safety_text::withOffer(text, offer, sizeof(offer));
    return offer;
}

bool endsWith(const char *text, const std::string &tail) {
    const std::size_t length = std::strlen(text);
    return length >= tail.size() &&
           std::strcmp(text + length - tail.size(), tail.c_str()) == 0;
}

// Every text the Error page can get from the interlock, from homing, from the
// servo's alarms and from the board's own supply reading.
std::set<std::string> everyText() {
    std::set<std::string> texts{motor_safety_text::unexplained(), motor_safety_text::noPower()};
    for (Fault fault : FAULTS) texts.insert(motor_safety_text::forFault(fault));
    for (State state : STATES) texts.insert(motor_safety_text::forState(state));
    for (Homing reason : HOMING) texts.insert(motor_safety_text::forHoming(reason));
    for (uint16_t alarm : ALARMS) texts.insert(alarmText(alarm));
    return texts;
}

}  // namespace

void test_each_fault_names_its_number() {
    for (Fault fault : FAULTS) {
        const char *text = motor_safety_text::forFault(fault);
        const std::string code = " Code G" + std::to_string(static_cast<int>(fault));
        TEST_ASSERT_TRUE_MESSAGE(endsWith(text, code), text);
    }
    TEST_ASSERT_EQUAL_STRING(motor_safety_text::unexplained(),
                             motor_safety_text::forFault(Fault::None));
}

void test_each_state_that_refuses_pulses_has_its_own_code() {
    TEST_ASSERT_TRUE(endsWith(motor_safety_text::forState(State::MonitorSilent), " Code B1"));
    TEST_ASSERT_TRUE(endsWith(motor_safety_text::forState(State::DriveNotStepDir), " Code B2"));
    TEST_ASSERT_TRUE(endsWith(motor_safety_text::forState(State::HatMissing), " Code B5"));
    // A state that allows pulses explains no refusal.
    for (State state : STATES) {
        const bool explained = std::strcmp(motor_safety_text::unexplained(),
                                           motor_safety_text::forState(state)) != 0;
        TEST_ASSERT_EQUAL(!step_dir_interlock::pulsesAllowed(state), explained);
    }
    TEST_ASSERT_EQUAL_STRING(
        "Homing stopped. Restart the OSSM. If it happens again, contact support. Code H0",
        motor_safety_text::unexplained());
}

void test_each_failed_home_has_its_own_code() {
    for (Homing reason : HOMING) {
        const char *text = motor_safety_text::forHoming(reason);
        const std::string code = " Code H" + std::to_string(static_cast<int>(reason));
        TEST_ASSERT_TRUE_MESSAGE(endsWith(text, code), text);
    }
    TEST_ASSERT_TRUE(endsWith(motor_safety_text::noPower(), " Code H7"));
}

void test_an_alarm_text_ends_in_the_alarms_number() {
    TEST_ASSERT_TRUE(endsWith(alarmText(0x12).c_str(), " Code A12"));
    TEST_ASSERT_TRUE(endsWith(alarmText(0x15).c_str(), " Code A15"));
    TEST_ASSERT_TRUE(endsWith(alarmText(0x05).c_str(), " Code A05"));
    // Only the motor's own power switched off and on clears an alarm.
    TEST_ASSERT_TRUE(alarmText(0x12).find("off and on") != std::string::npos);
    TEST_ASSERT_TRUE(alarmText(0x15).find("off and on") != std::string::npos);
    // The register's widest value still fits.
    TEST_ASSERT_TRUE(endsWith(alarmText(0xFFFF).c_str(), " Code AFFFF"));
}

// The page that offers to go on without the servo's readings says what that
// costs, and keeps the code of the fault.
void test_the_offer_names_what_is_given_up_and_keeps_the_code() {
    const std::string stopped = offerFor(motor_safety_text::forFault(Fault::TelemetryStale));
    const std::string refused = offerFor(motor_safety_text::forState(State::MonitorSilent));
    TEST_ASSERT_TRUE(endsWith(stopped.c_str(), " Code G2"));
    TEST_ASSERT_TRUE(endsWith(refused.c_str(), " Code B1"));
    for (const std::string &text : {stopped, refused}) {
        TEST_ASSERT_TRUE(text.find("without the force limit") != std::string::npos);
        TEST_ASSERT_TRUE(text.find("off and on") < text.find("go on without"));
    }
}

// No fault survives a restart, so no text sends the customer straight to
// support: each one names something to do first.
void test_every_text_names_a_step_the_customer_can_take() {
    for (const std::string &text : everyText()) {
        std::size_t step = std::string::npos;
        for (const char *words : {"restart", "Restart", "off and on"})
            step = std::min(step, text.find(words));
        TEST_ASSERT_TRUE_MESSAGE(step != std::string::npos, text.c_str());
        const std::size_t support = text.find("contact support");
        TEST_ASSERT_TRUE_MESSAGE(support == std::string::npos || step < support, text.c_str());
        TEST_ASSERT_TRUE_MESSAGE(text.find("Contact support") == std::string::npos, text.c_str());
    }
}

void test_no_page_text_is_an_engineering_reason() {
    std::set<std::string> reasons;
    for (bool sharedBus : {false, true}) {
        for (Fault fault : FAULTS) reasons.insert(step_dir_interlock::reason(fault, sharedBus));
        for (State state : STATES) reasons.insert(step_dir_interlock::reason(state, sharedBus));
    }
    for (const std::string &text : everyText()) {
        for (const std::string &reason : reasons)
            TEST_ASSERT_NULL_MESSAGE(std::strstr(text.c_str(), reason.c_str()), text.c_str());
        for (const char *word : {"RS485", "STEP/DIR", "HAT", "telemetry", "Hz", "review", "0x"})
            TEST_ASSERT_NULL_MESSAGE(std::strstr(text.c_str(), word), text.c_str());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_each_fault_names_its_number);
    RUN_TEST(test_each_state_that_refuses_pulses_has_its_own_code);
    RUN_TEST(test_each_failed_home_has_its_own_code);
    RUN_TEST(test_an_alarm_text_ends_in_the_alarms_number);
    RUN_TEST(test_the_offer_names_what_is_given_up_and_keeps_the_code);
    RUN_TEST(test_every_text_names_a_step_the_customer_can_take);
    RUN_TEST(test_no_page_text_is_an_engineering_reason);
    return UNITY_END();
}
