#include <unity.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sstream>
#include <string>

#include "MenuItems.h"
#include "NetworkErrorText.h"
#include "QrCapacity.h"
#include "motor_safety_text.h"
#include "pairing_logic.h"
#include "pairing_session.h"
#include "ui.h"

using ui::qr::byteCapacityLow;
using ui::qr::fitsLow;
using ui::SCREEN_HEIGHT;
using ui::SCREEN_WIDTH;
using ui::SCROLL_BAR_ROOM;

namespace {

// A buffer-only U8g2 display, as the firmware's 128x64 OLED sets it up.
uint8_t noBus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }

constexpr std::size_t BUFFER_BYTES = 128 * 64 / 8;

u8g2_t display;
uint8_t drawn[BUFFER_BYTES];

void resetDisplay() {
    u8g2_Setup_ssd1306_128x64_noname_f(&display, U8G2_R0, noBus, noBus);
    u8g2_InitDisplay(&display);
    u8g2_ClearBuffer(&display);
}

bool lit(int x, int y) {
    return (u8g2_GetBufferPtr(&display)[(y / 8) * 128 + x] >> (y % 8)) & 1;
}

bool blank() {
    const uint8_t *buffer = u8g2_GetBufferPtr(&display);
    for (std::size_t i = 0; i < BUFFER_BYTES; ++i) {
        if (buffer[i] != 0) return false;
    }
    return true;
}

// Draws the page and keeps a copy of the buffer in `drawn`.
void drawPage(const ui::TextPage &page) {
    resetDisplay();
    ui::drawTextPage(&display, page);
    std::memcpy(drawn, u8g2_GetBufferPtr(&display), BUFFER_BYTES);
}

bool sameAsDrawn(const ui::TextPage &page) {
    uint8_t before[BUFFER_BYTES];
    std::memcpy(before, drawn, BUFFER_BYTES);
    drawPage(page);
    return std::memcmp(before, drawn, BUFFER_BYTES) == 0;
}

std::string text(std::size_t length) {
    const std::string pattern = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789";
    std::string out;
    while (out.size() < length) out += pattern;
    out.resize(length);
    return out;
}

// The pairing page's URL on production builds is 45 characters before the
// code (RAD_SERVER + "?ossm=").
const std::string PAIRING_PREFIX = "https://dashboard.researchanddesire.com?ossm=";

}  // namespace

void setUp() {}
void tearDown() {}

void test_byte_capacity_at_low_matches_the_specification() {
    const std::size_t expected[] = {17, 32, 53, 78, 106, 134, 154, 192, 230, 271};
    for (uint8_t version = 1; version <= 10; ++version) {
        TEST_ASSERT_EQUAL_UINT32(expected[version - 1], byteCapacityLow(version));
    }
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(0));
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(11));
    TEST_ASSERT_EQUAL_UINT32(0, byteCapacityLow(40));
}

void test_fits_version_three_up_to_53_bytes() {
    TEST_ASSERT_TRUE(fitsLow(text(51).c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow(text(53).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(54).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(100).c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow(text(8192).c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow("", 3));
    TEST_ASSERT_TRUE(fitsLow(text(17).c_str(), 1));
    TEST_ASSERT_FALSE(fitsLow(text(18).c_str(), 1));
    TEST_ASSERT_TRUE(fitsLow(text(271).c_str(), 10));
    TEST_ASSERT_FALSE(fitsLow(text(272).c_str(), 10));
}

void test_does_not_fit_unknown_versions_or_no_text() {
    TEST_ASSERT_FALSE(fitsLow(nullptr, 3));
    TEST_ASSERT_FALSE(fitsLow("", 0));
    TEST_ASSERT_FALSE(fitsLow("A", 0));
    TEST_ASSERT_FALSE(fitsLow("A", 11));
}

void test_reads_no_further_than_one_byte_past_the_capacity() {
    // 54 bytes and no terminator: the check stops at the 54th.
    char unterminated[54];
    std::memset(unterminated, 'A', sizeof(unterminated));
    TEST_ASSERT_FALSE(fitsLow(unterminated, 3));
}

void test_the_firmware_qr_texts_fit_version_three() {
    TEST_ASSERT_TRUE(fitsLow(ui::strings::helpQr, 3));
    TEST_ASSERT_TRUE(fitsLow(ui::strings::wifiQr, 3));
    // A 6-character pairing code: 51 bytes, two to spare.
    TEST_ASSERT_EQUAL(45, PAIRING_PREFIX.size());
    TEST_ASSERT_TRUE(fitsLow((PAIRING_PREFIX + "A3F9XC").c_str(), 3));
    TEST_ASSERT_TRUE(fitsLow((PAIRING_PREFIX + "A3F9XCBD").c_str(), 3));
    TEST_ASSERT_FALSE(fitsLow((PAIRING_PREFIX + "A3F9XCBDE").c_str(), 3));
}

void test_draw_qr_draws_text_that_fits() {
    resetDisplay();
    ui::drawQR(&display, text(53).c_str(), 0, 0);
    TEST_ASSERT_FALSE(blank());
    // The finder pattern's top-left module.
    TEST_ASSERT_TRUE(lit(0, 0));
}

void test_draw_qr_draws_nothing_for_text_that_does_not_fit() {
    resetDisplay();
    ui::drawQR(&display, text(54).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
    ui::drawQR(&display, text(100).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
    ui::drawQR(&display, text(8192).c_str(), 0, 0);
    TEST_ASSERT_TRUE(blank());
}

void test_text_page_draws_a_qr_that_fits() {
    const std::string url = text(53);
    ui::TextPage page;
    page.qrUrl = url.c_str();
    drawPage(page);
    TEST_ASSERT_FALSE(blank());
    // Version 3 at scale 2 is 58 pixels, in the bottom-right corner.
    TEST_ASSERT_TRUE(lit(128 - 58, 64 - 58));
}

void test_text_page_with_a_100_character_qr_url_draws_no_qr() {
    const std::string url = text(100);
    ui::TextPage page;
    page.qrUrl = url.c_str();
    drawPage(page);
    TEST_ASSERT_TRUE(blank());

    const std::string justOver = text(54);
    page.qrUrl = justOver.c_str();
    drawPage(page);
    TEST_ASSERT_TRUE(blank());
}

void test_pairing_page_without_room_for_the_qr_still_shows_the_code() {
    const std::string code = "A3F9XCBDE2";
    const std::string url = PAIRING_PREFIX + code;
    ui::TextPage withUrl = ui::pages::pairingPage;
    withUrl.subtitle = code.c_str();
    withUrl.qrUrl = url.c_str();
    ui::TextPage withoutUrl = ui::pages::pairingPage;
    withoutUrl.subtitle = code.c_str();

    // The page is drawn as if it had no QR code: title, code and body at
    // full width.
    drawPage(withoutUrl);
    TEST_ASSERT_FALSE(blank());
    TEST_ASSERT_TRUE(sameAsDrawn(withUrl));

    // With a 6-character code the QR code is drawn.
    const std::string fits = PAIRING_PREFIX + "A3F9XC";
    withUrl.subtitle = "A3F9XC";
    withUrl.qrUrl = fits.c_str();
    drawPage(withUrl);
    TEST_ASSERT_TRUE(lit(128 - 58, 64 - 58));
}

void test_text_page_with_a_100_character_subtitle_is_cut_short() {
    // Too wide in either font, so it is drawn on two lines. Each line is
    // wider than the screen from its 31st character on, so a 62-character
    // subtitle already fills both lines.
    const std::string filled = text(62);
    ui::TextPage page;
    page.title = "Update Available";
    page.subtitle = filled.c_str();
    page.bottomText = "Click to install";
    drawPage(page);
    TEST_ASSERT_FALSE(blank());

    for (const std::size_t length : {64u, 65u, 66u, 100u, 1000u}) {
        const std::string subtitle = text(length);
        page.subtitle = subtitle.c_str();
        TEST_ASSERT_TRUE_MESSAGE(sameAsDrawn(page), subtitle.c_str());
    }
}

void test_text_page_with_a_short_subtitle_is_unchanged() {
    // Fits in the medium font: one line, as before.
    ui::TextPage page;
    page.title = "Update Available";
    page.subtitle = "1.0.77";
    page.bottomText = "Click to install";
    drawPage(page);
    TEST_ASSERT_FALSE(blank());

    // Split in two halves, both under the buffer's size.
    const std::string twoLines = text(40);
    page.subtitle = twoLines.c_str();
    drawPage(page);
    TEST_ASSERT_FALSE(blank());
}

// The pattern pages are the text pages with a scroll bar.
constexpr int PATTERN_COUNT = 7;

ui::TextPage patternPage(int index) {
    ui::TextPage page;
    page.title = ui::strings::strokeEngineNames[index];
    page.body = ui::strings::strokeEngineDescriptions[index];
    page.scrollPercent = ui::scrollPercent(index, PATTERN_COUNT);
    return page;
}

void test_pattern_pages_keep_their_text_clear_of_the_scroll_bar() {
    for (int index = 0; index < PATTERN_COUNT; ++index) {
        // The scroll bar alone, where the page draws it.
        ui::TextPage barOnly;
        barOnly.scrollPercent = ui::scrollPercent(index, PATTERN_COUNT);
        drawPage(barOnly);
        uint8_t bar[BUFFER_BYTES];
        std::memcpy(bar, drawn, BUFFER_BYTES);

        drawPage(patternPage(index));
        for (int x = SCREEN_WIDTH - SCROLL_BAR_ROOM; x < SCREEN_WIDTH; ++x) {
            for (int y = 0; y < SCREEN_HEIGHT; ++y) {
                const bool onBar = (bar[(y / 8) * 128 + x] >> (y % 8)) & 1;
                TEST_ASSERT_EQUAL_MESSAGE(onBar, lit(x, y),
                                          ui::strings::strokeEngineNames[index]);
            }
        }
    }
}

void test_pattern_descriptions_fit_the_screen_beside_the_scroll_bar() {
    for (int index = 0; index < PATTERN_COUNT; ++index) {
        resetDisplay();
        // drawTextPage puts the body under the bold title and its rule.
        u8g2_SetFont(&display, ui::Font::bold);
        const int top = u8g2_GetAscent(&display) + 4;
        u8g2_SetFont(&display, ui::Font::base);
        const int ascent = u8g2_GetAscent(&display);
        const int lines = ui::drawWrappedText(
            &display, 0, top, ui::strings::strokeEngineDescriptions[index],
            false, SCREEN_WIDTH - SCROLL_BAR_ROOM);
        const int lastBaseline = top + ascent + (lines - 1) * (ascent + 2);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(SCREEN_HEIGHT, lastBaseline,
                                          ui::strings::strokeEngineNames[index]);
    }
}

void test_a_page_without_a_scroll_bar_still_wraps_at_the_full_width() {
    // The first description reaches past the scroll bar's room at full width.
    ui::TextPage page = patternPage(0);
    page.scrollPercent = -1;
    drawPage(page);
    bool pastRoom = false;
    for (int x = SCREEN_WIDTH - SCROLL_BAR_ROOM; x < SCREEN_WIDTH; ++x) {
        for (int y = 0; y < SCREEN_HEIGHT; ++y) pastRoom |= lit(x, y);
    }
    TEST_ASSERT_TRUE(pastRoom);
}

void test_wifi_page_footers_fit() {
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::base);
    // Beside the setup page's version 3 QR code at scale 2 (58 pixels).
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH - 58 - 4,
                              u8g2_GetUTF8Width(&display, ui::strings::wifiBottom));
}

// The rows from just above the footer's text to the bottom of the screen hold
// the footer and nothing else: the page's other text ends above them.
void assertFooterStandsAlone(const ui::TextPage &page, const char *label) {
    TEST_ASSERT_NOT_NULL_MESSAGE(page.bottomText, label);
    ui::TextPage footerOnly;
    footerOnly.bottomText = page.bottomText;
    drawPage(footerOnly);
    uint8_t footer[BUFFER_BYTES];
    std::memcpy(footer, drawn, BUFFER_BYTES);

    u8g2_SetFont(&display, ui::Font::base);
    // drawTextPage puts the footer's baseline on row 62.
    const int firstRow = 62 - u8g2_GetAscent(&display) - 1;
    drawPage(page);
    for (int y = firstRow; y < SCREEN_HEIGHT; ++y) {
        for (int x = 0; x < SCREEN_WIDTH; ++x) {
            const bool inFooter = (footer[(y / 8) * 128 + x] >> (y % 8)) & 1;
            TEST_ASSERT_EQUAL_MESSAGE(inFooter, lit(x, y), label);
        }
    }
}

void test_error_page_footer_stays_clear_of_every_long_error_message() {
    const char *messages[] = {
        ui::strings::homingTookTooLong,
        ui::strings::strokeTooShort,
    };
    for (const char *message : messages) {
        ui::TextPage page = ui::pages::errorPage;
        page.body = message;
        assertFooterStandsAlone(page, message);
    }
}

// Every text the motor interlock can put on the Error page (#3462): each
// fault, each state that refuses pulses, and a refusal with no reason left.
void test_error_page_footer_stays_clear_of_every_motor_guard_text() {
    using step_dir_interlock::Fault;
    using step_dir_interlock::State;
    const char *messages[] = {
        motor_safety_text::forFault(Fault::TelemetryStale),
        motor_safety_text::forFault(Fault::MonitorNotRunning),
        motor_safety_text::forFault(Fault::DriveNotStepDir),
        motor_safety_text::forState(State::MonitorSilent),
        motor_safety_text::forState(State::DriveNotStepDir),
        motor_safety_text::forState(State::HatMissing),
        motor_safety_text::unexplained(),
        motor_safety_text::noPower(),
    };
    for (const char *message : messages) {
        ui::TextPage page = ui::pages::errorPage;
        page.body = message;
        assertFooterStandsAlone(page, message);
    }
}

void test_error_page_footer_stays_clear_of_every_failed_home() {
    using motor_safety_text::Homing;
    for (Homing reason : {Homing::SupplyTooWeak, Homing::SettingsNotReset, Homing::ForceCapNotReset,
                          Homing::HatAppeared, Homing::NoReference, Homing::Pressing,
                          Homing::NoStopFound}) {
        ui::TextPage page = ui::pages::errorPage;
        page.body = motor_safety_text::forHoming(reason);
        assertFooterStandsAlone(page, page.body);
    }
}

void test_error_page_footer_stays_clear_of_every_alarm_text() {
    for (uint16_t alarm : {0x12, 0x14, 0x15, 0xAA}) {
        char text[motor_safety_text::alarmTextSize];
        motor_safety_text::forAlarm(alarm, text, sizeof(text));
        ui::TextPage page = ui::pages::errorPage;
        page.body = text;
        assertFooterStandsAlone(page, text);
    }
}

// The Error page of a servo that stopped answering, with the offer to go on
// without its readings (src/ossm/pages/error.cpp).
void test_error_page_footer_stays_clear_of_the_offer() {
    const char *messages[] = {
        motor_safety_text::forFault(step_dir_interlock::Fault::TelemetryStale),
        motor_safety_text::forState(step_dir_interlock::State::MonitorSilent),
    };
    for (const char *message : messages) {
        char text[motor_safety_text::offerTextSize];
        motor_safety_text::withOffer(message, text, sizeof(text));
        ui::TextPage page = ui::pages::errorPage;
        page.body = text;
        page.bottomText = ui::strings::withoutHatBottom;
        assertFooterStandsAlone(page, text);
    }
}

// The pages for a weak supply, a skipping belt and a hot motor.
void test_notice_pages_keep_their_text_clear_of_the_footer() {
    char body[96];
    std::snprintf(body, sizeof(body), ui::strings::lowSupplyBody, 9.9);
    ui::TextPage page;
    page.title = ui::strings::lowSupplyTitle;
    page.body = body;
    page.bottomText = ui::strings::lowSupplyDismiss;
    assertFooterStandsAlone(page, body);

    page.title = ui::strings::beltSlipTitle;
    page.body = ui::strings::beltSlipBody;
    page.bottomText = ui::strings::beltSlipPress;
    assertFooterStandsAlone(page, page.body);

    assertFooterStandsAlone(ui::pages::beltSlippedPage, "belt slipped");
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::base);
    TEST_ASSERT_LESS_OR_EQUAL(
        SCREEN_WIDTH, u8g2_GetUTF8Width(&display, ui::strings::beltSlippedBottom));

    std::snprintf(body, sizeof(body), ui::strings::coolDownBody, 60, 100);
    page.title = ui::strings::coolDownTitle;
    page.body = body;
    page.bottomText = ui::strings::skip;
    assertFooterStandsAlone(page, body);
}

void test_help_after_an_error_says_what_its_click_does() {
    TEST_ASSERT_EQUAL_STRING("Click to exit", ui::pages::helpPage.bottomText);
    TEST_ASSERT_NOT_EQUAL(ui::pages::helpPage.bottomText,
                          ui::pages::errorHelpPage.bottomText);
    TEST_ASSERT_EQUAL_STRING(ui::pages::helpPage.qrUrl,
                             ui::pages::errorHelpPage.qrUrl);
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::base);
    // Beside the help page's version 3 QR code at scale 2 (58 pixels).
    TEST_ASSERT_LESS_OR_EQUAL(
        SCREEN_WIDTH - 58 - 4,
        u8g2_GetUTF8Width(&display, ui::pages::errorHelpPage.bottomText));
}

void test_update_pages_keep_their_text_out_of_the_header_icons() {
    const ui::TextPage pages[] = {ui::pages::updateCheckingPage,
                                  ui::pages::noUpdatePage};
    for (const ui::TextPage &page : pages) {
        drawPage(page);
        for (int x = ui::ICON_AREA_X; x < SCREEN_WIDTH; ++x) {
            for (int y = 0; y < ui::HEADER_HEIGHT; ++y) {
                TEST_ASSERT_FALSE_MESSAGE(lit(x, y), page.body);
            }
        }
        // The whole message is on the screen, inside its width.
        resetDisplay();
        u8g2_SetFont(&display, ui::Font::base);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(
            SCREEN_WIDTH, u8g2_GetUTF8Width(&display, page.body), page.body);
    }
    assertFooterStandsAlone(ui::pages::noUpdatePage, "no update");
}

// An update that finds too little memory says what helps, as pages/update.cpp
// draws it: every line fits, and the advice ends above the footer.
void test_update_failed_for_memory_says_what_to_do() {
    ui::TextPage page = ui::pages::updateFailedPage;
    page.subtitle = ui::strings::reasonLowMemory;
    drawPage(page);
    uint8_t reasonOnly[BUFFER_BYTES];
    std::memcpy(reasonOnly, drawn, BUFFER_BYTES);

    page.body = ui::strings::updateLowMemoryBody;
    assertFooterStandsAlone(page, page.body);
    TEST_ASSERT_TRUE(std::memcmp(reasonOnly, drawn, BUFFER_BYTES) != 0);
    u8g2_SetFont(&display, ui::Font::base);
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH,
                              u8g2_GetUTF8Width(&display, "Restart the OSSM"));
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH,
                              u8g2_GetUTF8Width(&display, "and try again."));
}

// The page for an update that isn't a signed R+D release: every line fits, the
// reason stands on one line, and the advice ends above the footer.
void test_update_refused_says_what_to_do() {
    const ui::TextPage page = ui::pages::updateRefusedPage;
    assertFooterStandsAlone(page, page.body);
    // Too wide for the medium font, like "Could not reach server".
    u8g2_SetFont(&display, ui::Font::bold);
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH,
                              u8g2_GetUTF8Width(&display, page.subtitle));
    u8g2_SetFont(&display, ui::Font::base);
    const std::string body = page.body;
    std::size_t start = 0;
    int lines = 0;
    while (start <= body.size()) {
        const std::size_t end = std::min(body.find('\n', start), body.size());
        const std::string line = body.substr(start, end - start);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(
            SCREEN_WIDTH, u8g2_GetUTF8Width(&display, line.c_str()),
            line.c_str());
        start = end + 1;
        ++lines;
    }
    TEST_ASSERT_EQUAL(3, lines);
}

void test_closed_setup_page_says_what_happened() {
    const ui::TextPage page = ui::pages::wifiClosedPage;
    assertFooterStandsAlone(page, page.body);
    u8g2_SetFont(&display, ui::Font::medium);
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH,
                              u8g2_GetUTF8Width(&display, page.subtitle));
    u8g2_SetFont(&display, ui::Font::base);
    TEST_ASSERT_EQUAL_STRING("Nobody used it for\na few minutes.", page.body);
    TEST_ASSERT_LESS_OR_EQUAL(
        SCREEN_WIDTH, u8g2_GetUTF8Width(&display, "Nobody used it for"));
}

// Why the OSSM could not join a network that was saved on the setup page: the
// reason on one line, and what to do on two that fit above the footer.
void test_a_failed_join_says_why_and_what_to_do() {
    const ui::TextPage pages[] = {ui::pages::wifiWrongPasswordPage,
                                  ui::pages::wifiNotFoundPage,
                                  ui::pages::wifiNotJoinedPage};
    for (const ui::TextPage &page : pages) {
        assertFooterStandsAlone(page, page.subtitle);
        TEST_ASSERT_EQUAL_STRING("Wi-Fi Setup", page.title);
        TEST_ASSERT_EQUAL_STRING("Click to exit", page.bottomText);
        u8g2_SetFont(&display, ui::Font::medium);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(
            SCREEN_WIDTH, u8g2_GetUTF8Width(&display, page.subtitle),
            page.subtitle);
        u8g2_SetFont(&display, ui::Font::base);
        const std::string body = page.body;
        const std::size_t end = body.find('\n');
        TEST_ASSERT_TRUE_MESSAGE(end != std::string::npos, page.body);
        for (const std::string &line :
             {body.substr(0, end), body.substr(end + 1)}) {
            TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(
                SCREEN_WIDTH, u8g2_GetUTF8Width(&display, line.c_str()),
                line.c_str());
        }
    }
}

// The page while the OSSM tries it names the network, whatever its name is.
void test_the_joining_page_has_room_for_the_longest_names() {
    for (const char *name :
         {"Home", "The Quick Brown Fox Jumps Over 1",
          "WWWWWWWWWWWWWWWWWWWWWWWWWWWWWWWW",
          "W W W W W W W W W W W W W W W W ", "Caf\xc3\xa9 \xf0\x9f\x8f\xa0"}) {
        ui::TextPage page = ui::pages::wifiJoiningPage;
        page.body = name;
        assertFooterStandsAlone(page, name);
        ui::TextPage withoutName = page;
        withoutName.body = nullptr;
        TEST_ASSERT_FALSE_MESSAGE(sameAsDrawn(withoutName), name);
    }
    TEST_ASSERT_EQUAL_STRING("Click to cancel",
                             ui::pages::wifiJoiningPage.bottomText);
}

// With no Wi-Fi, Pairing and Update show the setup page under their own title
// and say why: the same QR code and footer as Wi-Fi Setup, and every pixel of
// the body beside the QR code and above the footer.
void test_pairing_and_update_setup_pages_say_they_need_wifi() {
    const ui::TextPage pages[] = {ui::pages::pairingWifiPage,
                                  ui::pages::updateWifiPage};
    const char *titles[] = {"Pairing", "Update"};
    for (int i = 0; i < 2; ++i) {
        const ui::TextPage &page = pages[i];
        TEST_ASSERT_EQUAL_STRING(titles[i], page.title);
        TEST_ASSERT_EQUAL_STRING(ui::pages::wifiDisconnectedPage.qrUrl,
                                 page.qrUrl);
        TEST_ASSERT_EQUAL_STRING(ui::pages::wifiDisconnectedPage.bottomText,
                                 page.bottomText);
        TEST_ASSERT_EQUAL_STRING_LEN("Needs Wi-Fi.", page.body, 12);

        ui::TextPage withoutBody = page;
        withoutBody.body = nullptr;
        drawPage(withoutBody);
        uint8_t rest[BUFFER_BYTES];
        std::memcpy(rest, drawn, BUFFER_BYTES);
        u8g2_SetFont(&display, ui::Font::base);
        // drawTextPage puts the footer's baseline on row 62.
        const int footerTop = 62 - u8g2_GetAscent(&display) - 1;

        drawPage(page);
        int bodyPixels = 0;
        for (int y = 0; y < SCREEN_HEIGHT; ++y) {
            for (int x = 0; x < SCREEN_WIDTH; ++x) {
                const bool inRest = (rest[(y / 8) * 128 + x] >> (y % 8)) & 1;
                if (!lit(x, y) || inRest) continue;
                ++bodyPixels;
                // Beside the version 3 QR code at scale 2 (58 pixels).
                TEST_ASSERT_LESS_THAN_MESSAGE(SCREEN_WIDTH - 58 - 4, x, titles[i]);
                TEST_ASSERT_LESS_THAN_MESSAGE(footerTop, y, titles[i]);
            }
        }
        TEST_ASSERT_GREATER_THAN_MESSAGE(0, bodyPixels, titles[i]);
    }
}

// The code page counts down in its footer, beside the QR code.
void test_pairing_countdown_fits_beside_the_qr_code() {
    const std::string url = PAIRING_PREFIX + "WWWWWW";
    for (const uint32_t seconds : {300u, 299u, 248u, 60u, 9u, 0u}) {
        char left[8];
        pairing_session::formatCountdown(left, sizeof(left), seconds);
        char footer[24];
        snprintf(footer, sizeof(footer), ui::strings::pairingTimeLeft, left);
        resetDisplay();
        u8g2_SetFont(&display, ui::Font::base);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(SCREEN_WIDTH - 58 - 4,
                                          u8g2_GetUTF8Width(&display, footer), footer);

        // The other texts end above it.
        ui::TextPage page = ui::pages::pairingPage;
        page.subtitle = "WWWWWW";
        page.bottomText = footer;
        assertFooterStandsAlone(page, footer);
        page.qrUrl = url.c_str();
        drawPage(page);
        TEST_ASSERT_TRUE(lit(SCREEN_WIDTH - 58, SCREEN_HEIGHT - 58));
    }
}

// The countdown redraws only the bottom text. The screen looks as if the
// whole page had been drawn again, whatever stood there before.
void test_redrawing_the_countdown_leaves_the_page_as_a_whole_draw_would() {
    const std::string url = PAIRING_PREFIX + "A3F9XC";
    ui::TextPage page = ui::pages::pairingPage;
    page.subtitle = "A3F9XC";
    for (const char *qrUrl : {url.c_str(), static_cast<const char *>(nullptr)}) {
        page.qrUrl = qrUrl;
        page.bottomText = "0:59 left";
        drawPage(page);
        uint8_t whole[BUFFER_BYTES];
        std::memcpy(whole, drawn, BUFFER_BYTES);

        page.bottomText = "4:48 left";
        drawPage(page);
        TEST_ASSERT_TRUE(std::memcmp(whole, drawn, BUFFER_BYTES) != 0);
        page.bottomText = "0:59 left";
        ui::drawTextPageBottom(&display, page);
        TEST_ASSERT_EQUAL_MEMORY(whole, u8g2_GetBufferPtr(&display), BUFFER_BYTES);
    }
}

// Every way a pairing window can fail has its own words, and they fit.
void test_failed_pairing_pages_say_why_and_fit() {
    using pairing_session::Failure;
    using pairing_session::Phase;
    for (const Failure failure :
         {Failure::Wifi, Failure::Server, Failure::LowMemory, Failure::RateLimited,
          Failure::Replaced, Failure::Refused, Failure::Storage}) {
        const char *code = pairing_session::networkErrorCode(Phase::Failed, failure);
        ui::TextPage page = ui::pages::pairingFailedPage;
        page.subtitle = ui::networkErrorReason(code);
        page.body = ui::networkErrorHint(code);
        TEST_ASSERT_NOT_EQUAL_MESSAGE(0, std::strcmp(ui::strings::reasonUnknown, page.subtitle), code);
        // On one line, in the medium font or in bold.
        resetDisplay();
        u8g2_SetFont(&display, ui::Font::bold);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(SCREEN_WIDTH, u8g2_GetUTF8Width(&display, page.subtitle),
                                          code);
        assertFooterStandsAlone(page, code);
    }
    // Pairing and Update take their words from one table.
    TEST_ASSERT_EQUAL_STRING(ui::strings::reasonUpdateRefused, ui::networkErrorReason("update-refused"));
    TEST_ASSERT_EQUAL_STRING(ui::strings::reasonUnknown, ui::networkErrorReason("no-such-code"));
    TEST_ASSERT_EQUAL_STRING(ui::strings::reasonUnknown, ui::networkErrorReason(nullptr));
    assertFooterStandsAlone(ui::pages::pairingExpiredPage, "expired");
}

// The ID for support is the last line of the "Already Paired" page.
void test_already_paired_page_shows_the_id_above_its_footer() {
    char id[pairing_logic::SUPPORT_ID_LENGTH + 1];
    pairing_logic::supportId("24:6F:28:DD:DD:DD", id);
    char body[64];
    snprintf(body, sizeof(body), ui::strings::alreadyPairedBody, id);
    TEST_ASSERT_EQUAL_STRING("This OSSM is linked\nto an account.\nID DDDDDD", body);

    ui::TextPage page = ui::pages::alreadyPairedPage;
    assertFooterStandsAlone(page, "without an ID");
    drawPage(page);
    page.body = body;
    assertFooterStandsAlone(page, body);
}

void test_retry_footer_fits_the_screen() {
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::base);
    TEST_ASSERT_LESS_OR_EQUAL(SCREEN_WIDTH,
                              u8g2_GetUTF8Width(&display, ui::strings::pairingRetry));
}

// With Wi-Fi up a click leaves Wi-Fi Setup and a hold erases the network and
// restarts (#3454): the footer names the click, as on every other page, and
// the body the hold, each line whole.
void test_the_connected_wifi_page_names_its_click_and_its_hold() {
    const ui::TextPage &page = ui::pages::wifiConnectedPage;
    TEST_ASSERT_EQUAL_STRING(ui::strings::skip, page.bottomText);
    assertFooterStandsAlone(page, "connected Wi-Fi page");

    std::istringstream lines(page.body);
    std::string line;
    int count = 0;
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::base);
    while (std::getline(lines, line)) {
        ++count;
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(SCREEN_WIDTH, u8g2_GetUTF8Width(&display, line.c_str()), line.c_str());
    }
    TEST_ASSERT_EQUAL(3, count);
}

void test_bluetooth_pages_fit_above_their_footer() {
    ui::TextPage unavailable;
    unavailable.title = ui::strings::bluetoothPairing;
    unavailable.body = ui::strings::blePairUnavailable;
    unavailable.bottomText = ui::strings::skip;
    assertFooterStandsAlone(unavailable, "could not start pairing");

    // As bluetooth.cpp draws Forget Bluetooth before a hold.
    const char *bodies[] = {ui::strings::bleForgetNone,
                            ui::strings::bleForgetBody};
    const char *counts[] = {"0 paired", "3 paired"};
    for (int i = 0; i < 2; ++i) {
        ui::TextPage forget;
        forget.title = ui::strings::forgetBluetooth;
        forget.subtitle = counts[i];
        forget.body = bodies[i];
        forget.bottomText = ui::strings::skip;
        assertFooterStandsAlone(forget, counts[i]);
    }
}

// After a mode chosen on the OSSM had to home first (#3456), the menu shows
// "Homing done", the mode's name and what the click does. Title and name stay
// out of the header icons, every play mode's name fits on one line, and the
// footer stands alone.
void test_homing_done_page_names_every_play_mode_on_one_line() {
    TEST_ASSERT_EQUAL_STRING("Homing done", ui::pages::homedModePage.title);
    TEST_ASSERT_EQUAL_STRING("Click to start",
                             ui::pages::homedModePage.bottomText);
    const Menu modes[] = {Menu::SimplePenetration, Menu::StrokeEngine,
                          Menu::WarmUp, Menu::Streaming};
    for (Menu mode : modes) {
        const char *name = menuStrings[mode];
        ui::TextPage page = ui::pages::homedModePage;
        page.subtitle = name;
        drawPage(page);
        for (int x = ui::ICON_AREA_X; x < SCREEN_WIDTH; ++x) {
            for (int y = 0; y < ui::HEADER_HEIGHT; ++y) {
                TEST_ASSERT_FALSE_MESSAGE(lit(x, y), name);
            }
        }
        // drawTextPage keeps a subtitle on one line in the medium font, or
        // in bold when that is too wide ("Simple Penetration"), and splits
        // it only when neither fits.
        resetDisplay();
        u8g2_SetFont(&display, ui::Font::bold);
        TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(
            SCREEN_WIDTH, u8g2_GetUTF8Width(&display, name), name);
        assertFooterStandsAlone(page, name);
    }
}

// ---- the nearest and the deepest point

// The frame round the chosen row is 120 pixels wide and the text starts at 6.
void test_every_menu_row_fits_its_frame() {
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::bold);
    for (int option = 0; option < Menu::NUM_OPTIONS; ++option) {
        for (const bool points : {false, true}) {
            const char *name = menuLabel(static_cast<Menu>(option), points);
            TEST_ASSERT_LESS_OR_EQUAL_MESSAGE(118 - 6, u8g2_GetUTF8Width(&display, name), name);
        }
    }
}

// Whether no pixel is lit from (left, top) up to but not (right, bottom).
bool empty(int left, int right, int top, int bottom) {
    for (int x = left; x < right; ++x)
        for (int y = top; y < bottom; ++y)
            if (lit(x, y)) return false;
    return true;
}

void test_the_page_with_both_points_fits_from_the_narrowest_to_the_full_travel() {
    using ui::PlayControl;
    uint8_t trace[ui::FORCE_CHART_W];
    std::memset(trace, 100, sizeof trace);
    const struct { float nearest, deepest; } travels[] = {{42, 47}, {0, 100}, {0, 2}, {98, 100}, {20, 60}, {0, 0}, {100, 100}};
    // Stroke Engine, the same with Force Limit and its trace, and Streaming.
    for (int mode = 0; mode < 3; ++mode) {
        for (const auto &travel : travels) {
            for (const PlayControl control : {PlayControl::STROKE, PlayControl::DEPTH}) {
                ui::PlayControlsData data{};
                data.speed = 100;
                data.sensation = data.force = data.buffer = 100;
                data.isStrokeEngine = mode < 2;
                data.isStreaming = mode == 2;
                data.showForce = mode == 1;
                if (mode == 1) {
                    data.forceTrace = trace;
                    data.forceTraceCount = ui::FORCE_CHART_W;
                }
                data.showPoints = true;
                data.nearest = travel.nearest;
                data.deepest = travel.deepest;
                data.activeControl = control;
                data.speedLabel = "Speed";
                data.strokeLabel = "Stroke";
                data.timeStr = "1:23:45";
                resetDisplay();
                ui::drawPlayControls(&display, data);
                char what[96];
                std::snprintf(what, sizeof what, "mode %d, %.0f..%.0f %%, control %d", mode, travel.nearest,
                              travel.deepest, static_cast<int>(control));

                // The bar is ten wide, its right edge at 118, or 123 without a
                // fourth bar. Filled from the nearest to the deepest point.
                const int right = mode == 0 ? 123 : 118, left = right - 10;
                const int top = SCREEN_HEIGHT - 50;
                int filled = 0;
                for (int y = top + 1; y < SCREEN_HEIGHT - 1; ++y) {
                    const float percent = 2 * (SCREEN_HEIGHT - y - 0.5f);
                    if (lit(left + 4, y)) ++filled;
                    if (percent > travel.nearest + 2 && percent < travel.deepest - 2)
                        TEST_ASSERT_TRUE_MESSAGE(lit(left + 4, y), what);
                    if (percent < travel.nearest - 2 || percent > travel.deepest + 4)
                        TEST_ASSERT_FALSE_MESSAGE(lit(left + 4, y), what);
                }
                // The narrowest travel can still be seen, unless it is at an
                // end, where the frame is.
                if (travel.nearest > 0 && travel.deepest < 100) TEST_ASSERT_GREATER_THAN_MESSAGE(0, filled, what);
                // The next bar stands clear of it.
                TEST_ASSERT_TRUE_MESSAGE(empty(right, right + 2, top, SCREEN_HEIGHT), what);

                // The name and the value stand between Speed and the arrow.
                u8g2_SetFont(&display, ui::Font::bold);
                const bool deepest = control == PlayControl::DEPTH;
                const int name = u8g2_GetUTF8Width(&display, deepest ? ui::strings::deepest : ui::strings::nearest);
                const int textRight = left - 9;
                const int speed = 14 + u8g2_GetUTF8Width(&display, "Speed");
                TEST_ASSERT_GREATER_THAN_MESSAGE(speed + 4, textRight - name, what);
                TEST_ASSERT_TRUE_MESSAGE(empty(speed, textRight - name, top, top + 12), what);
                TEST_ASSERT_TRUE_MESSAGE(empty(textRight, left - 4, top, SCREEN_HEIGHT), what);
                TEST_ASSERT_FALSE_MESSAGE(empty(textRight - name, textRight, top, top + 11), what);
                TEST_ASSERT_FALSE_MESSAGE(empty(textRight - 20, textRight, top + 13, top + 22), what);
                // The value and the load trace keep apart, and the arrow is whole.
                if (mode == 1) TEST_ASSERT_TRUE_MESSAGE(empty(14, 99, top + 22, ui::POINT_CHART_Y), what);
                int arrow = 0;
                for (int y = top; y < SCREEN_HEIGHT; ++y) arrow += lit(left - 2, y);
                for (int y = top; y < SCREEN_HEIGHT; ++y) arrow += lit(left - 4, y);
                TEST_ASSERT_EQUAL_INT_MESSAGE(1 + 5, arrow, what);
            }
        }
    }
}

void test_the_knob_line_of_the_play_page_fits_beside_the_icons(void) {
    // Shown while the person holds a controller back with the knob
    // (services/knobLimit.h). setHeader() draws it in capitals.
    resetDisplay();
    u8g2_SetFont(&display, ui::Font::header);
    std::string line(ui::strings::knobLimitsSpeed);
    for (char &letter : line) letter = static_cast<char>(toupper(letter));
    TEST_ASSERT_LESS_OR_EQUAL(ui::ICON_AREA_X, u8g2_GetStrWidth(&display, line.c_str()));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_byte_capacity_at_low_matches_the_specification);
    RUN_TEST(test_fits_version_three_up_to_53_bytes);
    RUN_TEST(test_does_not_fit_unknown_versions_or_no_text);
    RUN_TEST(test_reads_no_further_than_one_byte_past_the_capacity);
    RUN_TEST(test_the_firmware_qr_texts_fit_version_three);
    RUN_TEST(test_draw_qr_draws_text_that_fits);
    RUN_TEST(test_draw_qr_draws_nothing_for_text_that_does_not_fit);
    RUN_TEST(test_text_page_draws_a_qr_that_fits);
    RUN_TEST(test_text_page_with_a_100_character_qr_url_draws_no_qr);
    RUN_TEST(test_pairing_page_without_room_for_the_qr_still_shows_the_code);
    RUN_TEST(test_text_page_with_a_100_character_subtitle_is_cut_short);
    RUN_TEST(test_text_page_with_a_short_subtitle_is_unchanged);
    RUN_TEST(test_pattern_pages_keep_their_text_clear_of_the_scroll_bar);
    RUN_TEST(test_pattern_descriptions_fit_the_screen_beside_the_scroll_bar);
    RUN_TEST(test_a_page_without_a_scroll_bar_still_wraps_at_the_full_width);
    RUN_TEST(test_wifi_page_footers_fit);
    RUN_TEST(test_error_page_footer_stays_clear_of_every_long_error_message);
    RUN_TEST(test_error_page_footer_stays_clear_of_every_motor_guard_text);
    RUN_TEST(test_error_page_footer_stays_clear_of_every_failed_home);
    RUN_TEST(test_error_page_footer_stays_clear_of_every_alarm_text);
    RUN_TEST(test_error_page_footer_stays_clear_of_the_offer);
    RUN_TEST(test_notice_pages_keep_their_text_clear_of_the_footer);
    RUN_TEST(test_help_after_an_error_says_what_its_click_does);
    RUN_TEST(test_update_pages_keep_their_text_out_of_the_header_icons);
    RUN_TEST(test_update_failed_for_memory_says_what_to_do);
    RUN_TEST(test_update_refused_says_what_to_do);
    RUN_TEST(test_closed_setup_page_says_what_happened);
    RUN_TEST(test_a_failed_join_says_why_and_what_to_do);
    RUN_TEST(test_the_joining_page_has_room_for_the_longest_names);
    RUN_TEST(test_pairing_and_update_setup_pages_say_they_need_wifi);
    RUN_TEST(test_pairing_countdown_fits_beside_the_qr_code);
    RUN_TEST(test_redrawing_the_countdown_leaves_the_page_as_a_whole_draw_would);
    RUN_TEST(test_failed_pairing_pages_say_why_and_fit);
    RUN_TEST(test_already_paired_page_shows_the_id_above_its_footer);
    RUN_TEST(test_retry_footer_fits_the_screen);
    RUN_TEST(test_the_connected_wifi_page_names_its_click_and_its_hold);
    RUN_TEST(test_bluetooth_pages_fit_above_their_footer);
    RUN_TEST(test_homing_done_page_names_every_play_mode_on_one_line);
    RUN_TEST(test_every_menu_row_fits_its_frame);
    RUN_TEST(test_the_page_with_both_points_fits_from_the_narrowest_to_the_full_travel);
    RUN_TEST(test_the_knob_line_of_the_play_page_fits_beside_the_icons);
    return UNITY_END();
}
