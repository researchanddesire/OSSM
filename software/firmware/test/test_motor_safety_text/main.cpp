#include <unity.h>

#include <cstring>
#include <set>
#include <string>

#include "motor_safety_text.h"

using step_dir_interlock::Fault;
using step_dir_interlock::State;

void setUp() {}
void tearDown() {}

namespace {

const Fault FAULTS[] = {Fault::TelemetryStale, Fault::MonitorNotRunning, Fault::DriveNotStepDir};
const State STATES[] = {State::NoHat, State::HatMissing, State::Ready, State::MonitorSilent,
                        State::DriveNotStepDir};

bool endsWith(const char *text, const std::string &tail) {
    const std::size_t length = std::strlen(text);
    return length >= tail.size() &&
           std::strcmp(text + length - tail.size(), tail.c_str()) == 0;
}

// Every text the Error page can get from the interlock.
std::set<std::string> everyText() {
    std::set<std::string> texts{motor_safety_text::unexplained()};
    for (Fault fault : FAULTS) texts.insert(motor_safety_text::forFault(fault));
    for (State state : STATES) texts.insert(motor_safety_text::forState(state));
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

// No fault survives a restart, so no text sends the customer straight to
// support: each one names something to do first.
void test_every_text_names_a_step_the_customer_can_take() {
    for (const std::string &text : everyText()) {
        const std::size_t step = text.find("restart") != std::string::npos
            ? text.find("restart") : text.find("Restart");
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
        for (const char *word : {"RS485", "STEP/DIR", "HAT", "telemetry", "Hz", "review"})
            TEST_ASSERT_NULL_MESSAGE(std::strstr(text.c_str(), word), text.c_str());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_each_fault_names_its_number);
    RUN_TEST(test_each_state_that_refuses_pulses_has_its_own_code);
    RUN_TEST(test_every_text_names_a_step_the_customer_can_take);
    RUN_TEST(test_no_page_text_is_an_engineering_reason);
    return UNITY_END();
}
