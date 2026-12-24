#include <unity.h>

#include <fstream>
#include <sstream>
#include <string>

#include "services/communication/remote_surface.h"

using remote_surface::offersPath;

void setUp() {}
void tearDown() {}

static constexpr bool customer = false;
static constexpr bool bench = true;

// A page that waits for the knob ends with the firmware's own "done". A
// Bluetooth client that could say it would start the machine with the knob up.
void test_a_client_cannot_report_the_firmwares_own_results() {
    for (const char *path : {"event.done", "event.error", "event.updateUnavailable"}) {
        TEST_ASSERT_FALSE_MESSAGE(offersPath(path, customer), path);
        TEST_ASSERT_FALSE_MESSAGE(offersPath(path, bench), path);
    }
}

void test_the_safety_reset_is_for_the_bench() {
    TEST_ASSERT_FALSE(offersPath("target.guardReset", customer));
    TEST_ASSERT_TRUE(offersPath("target.guardReset", bench));
}

// Only builds that say so are bench builds. The native build says nothing, like
// a release build.
void test_an_image_is_a_customers_unless_it_says_otherwise() {
    TEST_ASSERT_FALSE(remote_surface::kBenchImage);
}

// What the RADR, the RAD App, the dashboard, Storylines and R&D Ops use.
void test_everything_the_controllers_use_is_still_offered() {
    for (const char *path :
         {"target.menu", "target.simplePenetration", "target.strokeEngine", "target.streaming",
          "target.warmUp", "target.pairing", "target.wifi", "target.update", "target.help",
          "target.restart", "target.home", "target.emergencyStop", "event.returnToMenu",
          "event.home", "event.emergencyStop", "button.enter", "encoder.main", "device.name",
          "motion.speed", "motion.stroke", "motion.depth", "motion.sensation", "motion.buffer",
          "motion.pattern", "motion.position", "motion.speedBle", "motion.forceLimit",
          "setting.speedKnobAsLimit", "setting.latencyCompensation", "pattern.play",
          "pattern.library", "motor.guard", "analog.expansion1", ""})
        TEST_ASSERT_TRUE_MESSAGE(offersPath(path, customer), path);
}

static std::string firmwareSource(const char *file) {
    const std::string here = __FILE__;
    const std::string root = here.substr(0, here.rfind("test/test_remote_surface"));
    std::ifstream in(root + file);
    TEST_ASSERT_TRUE_MESSAGE(in.good(), file);
    std::stringstream text;
    text << in.rdbuf();
    return text.str();
}

// The state machine can't run natively, so this reads its table: every way out
// of a start check into the mode asks for the knob again, whoever says "done".
void test_no_start_check_ends_without_reading_the_knob() {
    std::istringstream lines(firmwareSource("src/ossm/state/machine.h"));
    std::string line;
    int starts = 0;
    while (std::getline(lines, line)) {
        if (line.find(".preflight\"_s + ") == std::string::npos) continue;
        const size_t target = line.rfind(" = \"");
        const std::string to = target == std::string::npos ? "" : line.substr(target + 4);
        // Out of the check without a start.
        if (to.rfind("menu\"", 0) == 0 || to.rfind("homing\"", 0) == 0 ||
            to.rfind("error\"", 0) == 0)
            continue;
        ++starts;
        TEST_ASSERT_TRUE_MESSAGE(line.find("[isPreflightSafe]") != std::string::npos,
                                 line.c_str());
    }
    // Simple Penetration, Stroke Engine, Streaming, Ramp Test, Pressure Hold.
    TEST_ASSERT_EQUAL(5, starts);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_client_cannot_report_the_firmwares_own_results);
    RUN_TEST(test_the_safety_reset_is_for_the_bench);
    RUN_TEST(test_an_image_is_a_customers_unless_it_says_otherwise);
    RUN_TEST(test_everything_the_controllers_use_is_still_offered);
    RUN_TEST(test_no_start_check_ends_without_reading_the_knob);
    return UNITY_END();
}
