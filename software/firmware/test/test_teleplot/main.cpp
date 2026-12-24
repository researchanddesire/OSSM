#include <unity.h>

#include <cmath>
#include <cstring>

#include "teleplot_logic.h"

void setUp() {}
void tearDown() {}

void test_plot_commands() {
    teleplot::Command c;
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot", c));
    TEST_ASSERT_TRUE(c.on);
    TEST_ASSERT_EQUAL_UINT32(50, c.intervalMs);
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot 5", c));
    TEST_ASSERT_EQUAL_UINT32(30, c.intervalMs);
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot 99999", c));
    TEST_ASSERT_EQUAL_UINT32(1000, c.intervalMs);
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot 0", c));
    TEST_ASSERT_FALSE(c.on);
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot on", c));
    TEST_ASSERT_TRUE(c.on);
    TEST_ASSERT_TRUE(teleplot::parseCommand("plot off", c));
    TEST_ASSERT_FALSE(c.on);
    TEST_ASSERT_FALSE(teleplot::parseCommand("plotx", c));
    TEST_ASSERT_FALSE(teleplot::parseCommand("plot fast", c));
    TEST_ASSERT_FALSE(teleplot::parseCommand("plot 99999999999", c));
    TEST_ASSERT_FALSE(teleplot::parseCommand("hat", c));
}

void test_lines_are_teleplot_format() {
    char buffer[64];
    size_t used = 0;
    used = teleplot::append(buffer, sizeof(buffer), used, "amps", 1234, 1.256f, 2);
    used = teleplot::append(buffer, sizeof(buffer), used, "skip", 1234, NAN, 2);
    used = teleplot::append(buffer, sizeof(buffer), used, "lagMm", 1234, -0.5f, 1);
    TEST_ASSERT_EQUAL_STRING(">amps:1234:1.26\n>lagMm:1234:-0.5\n", buffer);
    TEST_ASSERT_EQUAL(strlen(buffer), used);
}

void test_a_line_that_does_not_fit_is_dropped_whole() {
    char buffer[20];
    size_t used = teleplot::append(buffer, sizeof(buffer), 0, "a", 1, 1.0f, 0);
    const size_t before = used;
    used = teleplot::append(buffer, sizeof(buffer), used, "longername", 123456, 1.0f, 3);
    TEST_ASSERT_EQUAL(before, used);
    TEST_ASSERT_EQUAL_STRING(">a:1:1\n", buffer);
}

void test_register_words_are_big_endian_after_the_header() {
    uint8_t frame[57] = {1, 3, 52};
    frame[3 + 2 * 5] = 0x0B;
    frame[3 + 2 * 5 + 1] = 0xB8;  // 3000
    TEST_ASSERT_EQUAL_UINT16(3000, teleplot::registerWord(frame, sizeof(frame), 5));
    TEST_ASSERT_EQUAL_UINT16(0, teleplot::registerWord(frame, sizeof(frame), 0x1A));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_plot_commands);
    RUN_TEST(test_lines_are_teleplot_format);
    RUN_TEST(test_a_line_that_does_not_fit_is_dropped_whole);
    RUN_TEST(test_register_words_are_big_endian_after_the_header);
    return UNITY_END();
}
