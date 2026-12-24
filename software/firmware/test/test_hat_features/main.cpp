// Which of the OSSM HAT's newer features an image offers (hat_features.h).
//
// A release image has none of them until a person has tested them at a machine;
// a staging or development image has them all. A feature that is not offered must
// look as if it didn't exist: in the menu, in the text commands and in the list
// that a Bluetooth controller reads.
#include <string>
#include <vector>

// Before Arduino.h, whose abs() is a macro.
#include "stiffness_logic.h"

#include <ArduinoFake.h>
#include <unity.h>

#define ESP_LOGI(...)
#include "command/command_pattern.hpp"
#include "command/commands.hpp"
#include "constants/Menu.h"
#include "ossm/state_json.hpp"

using hat_features::Features;

void setUp() {}
void tearDown() {}

namespace {
// One row per feature: what customers get today. A row turns to `true` together
// with its line in hat_features::release(), once its test list has passed.
struct Row {
    const char *name;
    bool Features::*offered;
    bool inRelease;
    int menu;             // its menu entry, or -1
    const char *command;  // its text command, or nullptr
    const char *path;     // its RAD BLE path, or nullptr
};
const Row rows[] = {
    {"Stiffness", &Features::stiffness, false, Menu::Stiffness, "set:stiffness:40", "motion.stiffness"},
    {"Pressure Hold", &Features::pressureHold, false, Menu::PressureHold, "go:pressureHold",
     "motion.pressureHold"},
    {"Teach by Hand", &Features::teachByHand, false, Menu::Teach, "go:teach", "motion.teach"},
    {"Find Depth", &Features::findDepth, false, Menu::FindDepth, nullptr, "motion.findDepth"},
    {"lead limit", &Features::leadLimit, false, -1, nullptr, nullptr},
    {"force reading decides", &Features::forceReadingDecides, false, -1, nullptr, nullptr},
};

std::vector<Menu> menuOf(const Features &features, bool hat = true) {
    Menu shown[Menu::NUM_OPTIONS];
    const int count = mainMenuOptions(hat, features, shown, false, false, false);
    return std::vector<Menu>(shown, shown + count);
}

bool shows(const std::vector<Menu> &menu, int option) {
    for (const Menu shown : menu)
        if (shown == option) return true;
    return false;
}

// Everything a person or a controller can see of one feature.
void expectOffered(const Row &row, const Features &features, bool offered) {
    TEST_ASSERT_EQUAL_MESSAGE(offered, features.*row.offered, row.name);
    if (row.menu >= 0) {
        TEST_ASSERT_EQUAL_MESSAGE(offered, shows(menuOf(features), row.menu), row.name);
        TEST_ASSERT_FALSE_MESSAGE(shows(menuOf(features, false), row.menu), row.name);
    }
    if (row.command != nullptr) {
        // Refused, like a word the OSSM doesn't know.
        TEST_ASSERT_EQUAL_MESSAGE(offered, isValidBleCommand(row.command, features), row.name);
        // And should it ever get past that, nothing changes.
        TEST_ASSERT_EQUAL_MESSAGE(offered, commandFromString(String(row.command), features).command != Commands::ignore,
                                  row.name);
    }
    if (row.path != nullptr) TEST_ASSERT_EQUAL_MESSAGE(offered, hat_features::offersPath(row.path, features), row.name);
}
}  // namespace

void test_a_release_image_offers_only_what_a_person_has_tested() {
    const Features release = hat_features::forTrack("main");
    for (const Row &row : rows) expectOffered(row, release, row.inRelease);
}

void test_staging_and_development_images_offer_everything() {
    for (const char *track : {"staging", "development"}) {
        const Features features = hat_features::forTrack(track);
        for (const Row &row : rows) expectOffered(row, features, true);
    }
}

void test_an_image_with_an_unknown_track_counts_as_a_release() {
    for (const char *track : {"", "Staging", "staging2", "stagin", "beta", "production"}) {
        const Features features = hat_features::forTrack(track);
        for (const Row &row : rows) TEST_ASSERT_EQUAL_MESSAGE(row.inRelease, features.*row.offered, track);
    }
    // This test program names no track.
    for (const Row &row : rows) TEST_ASSERT_EQUAL_MESSAGE(row.inRelease, hat_features::image.*row.offered, row.name);
}

void test_each_feature_has_its_own_switch() {
    for (const Row &on : rows) {
        Features features;
        features.*on.offered = true;
        for (const Row &row : rows) expectOffered(row, features, &row == &on);
    }
}

void test_a_release_image_keeps_the_rest_of_the_hat_menu() {
    const Features release = hat_features::forTrack("main");
    const auto menu = menuOf(release);
    for (const Menu option : {Menu::SimplePenetration, Menu::StrokeEngine, Menu::WarmUp, Menu::Streaming, Menu::Help,
                              Menu::MotorHealth, Menu::BeltTension, Menu::TensionTestSimple})
        TEST_ASSERT_TRUE_MESSAGE(shows(menu, option), menuStrings[option]);
    // Warm Up Mode, its remote command and the Force Limit stay.
    TEST_ASSERT_TRUE(isValidBleCommand("go:warmUp", release));
    TEST_ASSERT_TRUE(isValidBleCommand("set:force:30", release));
    TEST_ASSERT_TRUE(hat_features::offersPath("motion.forceLimit", release));
}

void test_the_answer_is_the_one_for_an_unknown_word() {
    const Features release = hat_features::forTrack("main");
    TEST_ASSERT_EQUAL(isValidBleCommand("go:unknown", release), isValidBleCommand("go:teach", release));
    TEST_ASSERT_EQUAL(isValidBleCommand("set:unknown:40", release), isValidBleCommand("set:stiffness:40", release));
    TEST_ASSERT_EQUAL(commandFromString(String("set:unknown:40"), release).command,
                      commandFromString(String("set:stiffness:40"), release).command);
}

void test_a_stiffness_stored_by_another_image_is_not_used() {
    TEST_ASSERT_EQUAL(stiffness::defaultPercent, stiffness::startPercent(40, false));
    TEST_ASSERT_EQUAL(40, stiffness::startPercent(40, true));
    TEST_ASSERT_EQUAL(0, stiffness::startPercent(0, true));
    // Nothing stored, or nonsense.
    TEST_ASSERT_EQUAL(stiffness::defaultPercent, stiffness::startPercent(-1, true));
    TEST_ASSERT_EQUAL(stiffness::defaultPercent, stiffness::startPercent(101, true));
}

void test_the_state_report_leaves_the_setting_out() {
    StateJsonInput in;
    in.hat = true;
    TEST_ASSERT_TRUE(std::string(buildStateJson(in).c_str()).find("stiffness") == std::string::npos);
    in.stiffness = 40;
    TEST_ASSERT_TRUE(std::string(buildStateJson(in).c_str()).find("\"stiffness\":40") != std::string::npos);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_release_image_offers_only_what_a_person_has_tested);
    RUN_TEST(test_staging_and_development_images_offer_everything);
    RUN_TEST(test_an_image_with_an_unknown_track_counts_as_a_release);
    RUN_TEST(test_each_feature_has_its_own_switch);
    RUN_TEST(test_a_release_image_keeps_the_rest_of_the_hat_menu);
    RUN_TEST(test_the_answer_is_the_one_for_an_unknown_word);
    RUN_TEST(test_a_stiffness_stored_by_another_image_is_not_used);
    RUN_TEST(test_the_state_report_leaves_the_setting_out);
    return UNITY_END();
}
