#include <unity.h>

#include "homed_mode_note.h"

using homed_mode_note::Note;
using homed_mode_note::none;

namespace {
constexpr int simplePenetration = 0;
constexpr int strokeEngine = 1;
constexpr int streaming = 2;
}  // namespace

void setUp() {}
void tearDown() {}

void test_a_mode_chosen_on_the_device_is_named_after_its_homing() {
    Note note;
    note.request(strokeEngine, true);
    TEST_ASSERT_EQUAL_INT(strokeEngine, note.take(true, strokeEngine));
}

void test_the_note_is_used_once() {
    Note note;
    note.request(strokeEngine, true);
    TEST_ASSERT_EQUAL_INT(strokeEngine, note.take(true, strokeEngine));
    // The next time the menu opens (after a mode is left, say) it is the list.
    TEST_ASSERT_EQUAL_INT(none, note.take(true, strokeEngine));
}

void test_a_remote_request_is_not_noted_and_clears_an_earlier_note() {
    Note note;
    note.request(streaming, false);
    TEST_ASSERT_EQUAL_INT(none, note.take(true, streaming));

    note.request(strokeEngine, true);
    note.request(streaming, false);
    TEST_ASSERT_EQUAL_INT(none, note.take(true, strokeEngine));
    TEST_ASSERT_EQUAL_INT(none, note.take(true, streaming));
}

void test_a_stopped_or_failed_homing_gives_the_plain_menu_and_clears_the_note() {
    Note note;
    note.request(simplePenetration, true);
    TEST_ASSERT_EQUAL_INT(none, note.take(false, simplePenetration));
    // A later homing that completes (boot, a remote's home) is not named.
    TEST_ASSERT_EQUAL_INT(none, note.take(true, simplePenetration));
}

void test_another_highlighted_entry_gives_the_plain_menu() {
    Note note;
    note.request(strokeEngine, true);
    TEST_ASSERT_EQUAL_INT(none, note.take(true, streaming));
    TEST_ASSERT_EQUAL_INT(none, note.take(true, strokeEngine));
}

void test_nothing_noted_gives_the_plain_menu() {
    Note note;
    TEST_ASSERT_EQUAL_INT(none, note.take(true, simplePenetration));
    TEST_ASSERT_EQUAL_INT(none, note.take(false, simplePenetration));
}

void test_the_latest_device_choice_wins() {
    Note note;
    note.request(simplePenetration, true);
    note.request(streaming, true);
    TEST_ASSERT_EQUAL_INT(streaming, note.take(true, streaming));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_mode_chosen_on_the_device_is_named_after_its_homing);
    RUN_TEST(test_the_note_is_used_once);
    RUN_TEST(test_a_remote_request_is_not_noted_and_clears_an_earlier_note);
    RUN_TEST(test_a_stopped_or_failed_homing_gives_the_plain_menu_and_clears_the_note);
    RUN_TEST(test_another_highlighted_entry_gives_the_plain_menu);
    RUN_TEST(test_nothing_noted_gives_the_plain_menu);
    RUN_TEST(test_the_latest_device_choice_wins);
    return UNITY_END();
}
