// The fonts that are cut down to a few glyphs (lib/ui/src/SmallFonts.h) draw
// each of them exactly like the library's whole font.

#include <unity.h>

#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "DisplayConstants.h"

namespace {

u8g2_t display;
uint8_t callback(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

struct Drawing {
    uint8_t pixels[128 * 64 / 8];
    int width;
};

Drawing draw(const uint8_t *font, uint16_t glyph) {
    u8g2_ClearBuffer(&display);
    u8g2_SetFont(&display, font);
    Drawing drawing;
    drawing.width = u8g2_DrawGlyph(&display, 40, 45, glyph);
    std::memcpy(drawing.pixels, u8g2_GetBufferPtr(&display), sizeof drawing.pixels);
    return drawing;
}

void sameGlyph(const uint8_t *small, const uint8_t *whole, uint16_t glyph) {
    char name[16];
    std::snprintf(name, sizeof name, "glyph 0x%04x", glyph);
    const Drawing expected = draw(whole, glyph), actual = draw(small, glyph);
    const uint8_t nothing[sizeof expected.pixels] = {};
    TEST_ASSERT_TRUE_MESSAGE(std::memcmp(expected.pixels, nothing, sizeof nothing) != 0, name);
    TEST_ASSERT_EQUAL_MESSAGE(expected.width, actual.width, name);
    TEST_ASSERT_EQUAL_UINT8_ARRAY_MESSAGE(expected.pixels, actual.pixels, sizeof expected.pixels, name);
}

}  // namespace

void setUp() {
    u8g2_Setup_ssd1306_i2c_128x64_noname_f(&display, U8G2_R0, callback, callback);
    u8g2_InitDisplay(&display);
    u8g2_SetPowerSave(&display, 0);
}
void tearDown() {}

void test_every_icon_is_the_one_of_the_whole_font() {
    using namespace ui::IconGlyph;
    for (const uint16_t glyph :
         {WIFI_OFF, WIFI_CONNECTING, WIFI_CONNECTED, WIFI_ERROR, BLE_CONNECTED, BLE_SMALL, EXCLAMATION})
        sameGlyph(ui::Font::icons, u8g2_font_siji_t_6x10, glyph);
}

void test_the_letters_of_the_start_animation_are_those_of_the_whole_font() {
    for (const char letter : {'O', 'S', 'M'}) sameGlyph(ui::Font::title, u8g2_font_maniac_tf, letter);
}

// What a page asks for by mistake is missing, not another glyph.
void test_a_glyph_that_was_cut_away_draws_nothing() {
    for (const uint8_t *font : {ui::Font::icons, ui::Font::title}) {
        for (const uint16_t glyph : {uint16_t('A'), uint16_t('Z'), uint16_t('a'), uint16_t(0xe001), uint16_t(0xe300)}) {
            const Drawing drawing = draw(font, glyph);
            const uint8_t nothing[sizeof drawing.pixels] = {};
            TEST_ASSERT_EQUAL(0, drawing.width);
            TEST_ASSERT_EQUAL_UINT8_ARRAY(nothing, drawing.pixels, sizeof nothing);
        }
    }
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_icon_is_the_one_of_the_whole_font);
    RUN_TEST(test_the_letters_of_the_start_animation_are_those_of_the_whole_font);
    RUN_TEST(test_a_glyph_that_was_cut_away_draws_nothing);
    return UNITY_END();
}
