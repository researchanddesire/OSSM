#include <unity.h>

#include <cstdint>
#include <cstring>
#include <set>
#include <string>

#include "motor_guard_logic.h"
#include "motor_safety_text.h"
#include "shared_bus_logic.h"

using motor_guard::Fault;
using motor_safety_text::Refusal;

void setUp() {}
void tearDown() {}

namespace {

constexpr uint8_t LAST_FAULT = static_cast<uint8_t>(Fault::HomingProgress);

const Refusal REFUSALS[] = {Refusal::MonitorSilent, Refusal::DriveNotStepDir,
                            Refusal::BusOwnedElsewhere, Refusal::SerialStopUnqualified,
                            Refusal::FeedbackNotReady, Refusal::Unexplained};

bool endsWith(const char *text, const std::string &tail) {
    const std::size_t length = std::strlen(text);
    return length >= tail.size() &&
           std::strcmp(text + length - tail.size(), tail.c_str()) == 0;
}

// Every text the Error page can get from the guard.
std::set<std::string> everyText() {
    std::set<std::string> texts;
    for (uint8_t value = 0; value <= LAST_FAULT + 1; ++value)
        texts.insert(motor_safety_text::forFault(static_cast<Fault>(value)));
    for (Refusal refusal : REFUSALS) texts.insert(motor_safety_text::forRefusal(refusal));
    return texts;
}

}  // namespace

void test_each_stored_fault_names_its_stored_value() {
    for (uint8_t value = 1; value <= LAST_FAULT; ++value) {
        const char *text = motor_safety_text::forFault(static_cast<Fault>(value));
        const std::string code = " Code G" + std::to_string(value);
        TEST_ASSERT_TRUE_MESSAGE(endsWith(text, code), text);
        TEST_ASSERT_NOT_NULL_MESSAGE(std::strstr(text, "Contact support."), text);
    }
}

void test_a_value_no_fault_has_is_code_g0() {
    TEST_ASSERT_EQUAL_STRING("Motor safety stop. Contact support. Code G0",
                             motor_safety_text::forFault(Fault::None));
    // A stored byte this firmware does not know (written by another build).
    TEST_ASSERT_EQUAL_STRING("Motor safety stop. Contact support. Code G0",
                             motor_safety_text::forFault(static_cast<Fault>(LAST_FAULT + 1)));
    TEST_ASSERT_EQUAL_STRING("Motor safety stop. Contact support. Code G0",
                             motor_safety_text::forFault(static_cast<Fault>(200)));
}

void test_each_refusal_has_its_own_code() {
    const char *codes[] = {" Code B1", " Code B2", " Code B3", " Code B4", " Code B5", " Code H0"};
    for (std::size_t i = 0; i < sizeof(REFUSALS) / sizeof(REFUSALS[0]); ++i) {
        const char *text = motor_safety_text::forRefusal(REFUSALS[i]);
        TEST_ASSERT_TRUE_MESSAGE(endsWith(text, codes[i]), text);
    }
    TEST_ASSERT_EQUAL_STRING(
        "Homing stopped. Restart the OSSM. If it happens again, contact support. Code H0",
        motor_safety_text::forRefusal(Refusal::Unexplained));
}

void test_a_refused_step_on_a_shared_bus_maps_to_its_refusal() {
    using shared_bus::Interlock;
    TEST_ASSERT_TRUE(motor_safety_text::refusalFor(Interlock::MonitorSilent) == Refusal::MonitorSilent);
    TEST_ASSERT_TRUE(motor_safety_text::refusalFor(Interlock::DriveNotStepDir) == Refusal::DriveNotStepDir);
    // Pulses allowed or no shared bus: no refusal on record.
    TEST_ASSERT_TRUE(motor_safety_text::refusalFor(Interlock::Ready) == Refusal::Unexplained);
    TEST_ASSERT_TRUE(motor_safety_text::refusalFor(Interlock::NotShared) == Refusal::Unexplained);
}

void test_no_page_text_is_an_engineering_reason() {
    std::set<std::string> reasons;
    for (uint8_t value = 0; value <= LAST_FAULT + 1; ++value)
        reasons.insert(motor_guard::reason(static_cast<Fault>(value)));
    for (auto state : {shared_bus::Interlock::Ready, shared_bus::Interlock::MonitorSilent,
                       shared_bus::Interlock::DriveNotStepDir}) {
        reasons.insert(shared_bus::reason(state, true));
        reasons.insert(shared_bus::reason(state, false));
    }
    for (const std::string &text : everyText()) {
        for (const std::string &reason : reasons)
            TEST_ASSERT_NULL_MESSAGE(std::strstr(text.c_str(), reason.c_str()), text.c_str());
        for (const char *word : {"RS485", "STEP/DIR", "telemetry", "Hz", "review"})
            TEST_ASSERT_NULL_MESSAGE(std::strstr(text.c_str(), word), text.c_str());
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_each_stored_fault_names_its_stored_value);
    RUN_TEST(test_a_value_no_fault_has_is_code_g0);
    RUN_TEST(test_each_refusal_has_its_own_code);
    RUN_TEST(test_a_refused_step_on_a_shared_bus_maps_to_its_refusal);
    RUN_TEST(test_no_page_text_is_an_engineering_reason);
    return UNITY_END();
}
