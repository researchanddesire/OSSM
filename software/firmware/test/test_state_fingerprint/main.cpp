// What makes the OSSM send its state to a Bluetooth client again.
#include <string>

#include <unity.h>

#include "state_fingerprint.h"

using state_fingerprint::Fields;
using state_fingerprint::Watch;

void setUp() {}
void tearDown() {}

namespace {
const char menu[] = "menu.idle";
const char stroke[] = "strokeEngine.idle";

struct Machine {
    const char *state = menu;
    int numbers[state_fingerprint::numberCount] = {10, 20, 30, 40, 2, 100, 1, 0};
    std::string error, code, version;
    std::string session = "0f1e2d3c-0000-4000-8000-000000000000";

    Fields<std::string> fields() const {
        return {state,
                {numbers[0], numbers[1], numbers[2], numbers[3], numbers[4], numbers[5], numbers[6], numbers[7]},
                error, code, version, session};
    }
};
}  // namespace

void test_the_first_state_is_always_sent() {
    Watch<std::string> watch;
    Machine machine;
    TEST_ASSERT_FALSE(watch.known());
    TEST_ASSERT_TRUE(watch.changed(machine.fields()));
    TEST_ASSERT_TRUE(watch.known());
    TEST_ASSERT_FALSE(watch.changed(machine.fields()));
}

void test_every_number_counts() {
    for (size_t i = 0; i < state_fingerprint::numberCount; ++i) {
        Watch<std::string> watch;
        Machine machine;
        watch.changed(machine.fields());
        ++machine.numbers[i];
        TEST_ASSERT_TRUE(watch.changed(machine.fields()));
        TEST_ASSERT_FALSE(watch.changed(machine.fields()));
    }
}

void test_the_state_and_every_text_count() {
    Watch<std::string> watch;
    Machine machine;
    watch.changed(machine.fields());
    machine.state = stroke;
    TEST_ASSERT_TRUE(watch.changed(machine.fields()));
    for (std::string *text : {&machine.error, &machine.code, &machine.version, &machine.session}) {
        *text = "12345";
        TEST_ASSERT_TRUE(watch.changed(machine.fields()));
        TEST_ASSERT_FALSE(watch.changed(machine.fields()));
        text->clear();
        TEST_ASSERT_TRUE(watch.changed(machine.fields()));
        TEST_ASSERT_FALSE(watch.changed(machine.fields()));
    }
}

void test_several_changes_at_once_are_one_message() {
    Watch<std::string> watch;
    Machine machine;
    watch.changed(machine.fields());
    machine.state = stroke;
    machine.numbers[0] = 55;
    machine.code = "ABCDE";
    TEST_ASSERT_TRUE(watch.changed(machine.fields()));
    TEST_ASSERT_FALSE(watch.changed(machine.fields()));
}

void test_a_new_client_gets_the_state_again() {
    Watch<std::string> watch;
    Machine machine;
    watch.changed(machine.fields());
    watch.forget();
    TEST_ASSERT_FALSE(watch.known());
    TEST_ASSERT_TRUE(watch.changed(machine.fields()));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_first_state_is_always_sent);
    RUN_TEST(test_every_number_counts);
    RUN_TEST(test_the_state_and_every_text_count);
    RUN_TEST(test_several_changes_at_once_are_one_message);
    RUN_TEST(test_a_new_client_gets_the_state_again);
    return UNITY_END();
}
