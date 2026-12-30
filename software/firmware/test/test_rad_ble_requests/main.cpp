// What the OSSM does with a request over RAD BLE in the state it is in.

#include "firmware.h"

#include <unity.h>

namespace {

constexpr float railSteps = 8000;

// A request as the server hands it to the firmware; "ok" or the answer's code.
std::string send(const std::string &operation, const std::string &path, const std::string &args = "{}") {
    JsonDocument request;
    deserializeJson(request, R"({"op":")" + operation + R"(","path":")" + path + R"(","args":)" + args + "}");
    const auto answer = handleCommand(request.as<JsonObjectConst>(), nullptr);
    return answer.ok ? "ok" : answer.code.c_str();
}
std::string target(const char *name) { return send("target.set", std::string("target.") + name); }

std::string where() {
    String name;
    OSSM::writeStateName(name);
    return name.c_str();
}
#define EXPECT(expected, actual) TEST_ASSERT_EQUAL_STRING(std::string(expected).c_str(), (actual).c_str())

// A homed OSSM with nothing on.
void inTheMenu() {
    static std::optional<Machine> machine;
    static OSSM commands;
    machine.emplace();
    stateMachine = &*machine;
    ossm = &commands;
    calibration = {};
    calibration.isHomed = true;
    calibration.measuredStrokeSteps = railSteps;
    settings = {};
    bleState = {};
    menuState.currentOption = Menu::SimplePenetration;
    USE_SPEED_KNOB_AS_LIMIT = true;
    WiFiClass::online = true;
    fake::drawing = false;
    fake::knobDown = true;
    homing::runs = 0;
    // motorMotion.cpp: the pulses that wait in the queue go with the stop, and
    // the OSSM no longer knows where the carriage is.
    whenTheMotorStops = [] {
        if (fake::drawing) calibration.isHomed = false;
        fake::drawing = false;
    };
    machine->set_current_states("menu.idle"_s);
}

}  // namespace

void setUp() {
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    inTheMenu();
}
void tearDown() {}

void test_leaving_a_drawing_keeps_the_home() {
    struct Way {
        const char *name;
        std::function<void()> leave;
    };
    const Way ways[] = {
        {"target.menu", [] { target("menu"); }},
        {"event.returnToMenu", [] { send("event.emit", "event.returnToMenu"); }},
        {"target.wifi", [] { target("wifi"); }},
        {"target.update", [] { target("update"); }},
        {"target.help", [] { target("help"); }},
        {"target.strokeEngine", [] { target("strokeEngine"); }},
        {"an update over Wi-Fi", [] { send("ota.start", "", R"({"transport":"wifi"})"); }},
        {"go:update", [] { ossm->ble_click("go:update"); }},
    };
    for (const Way &way : ways) {
        inTheMenu();
        EXPECT("ok", target("streaming"));
        EXPECT("streaming.idle", where());
        fake::drawing = true;
        way.leave();
        TEST_ASSERT_TRUE_MESSAGE(where().rfind("streaming", 0) != 0, way.name);
        TEST_ASSERT_TRUE_MESSAGE(calibration.isHomed, way.name);
        // The next mode starts without a homing.
        stateMachine->set_current_states("menu.idle"_s);
        EXPECT("ok", target("simplePenetration"));
        EXPECT("simplePenetration.idle", where());
        TEST_ASSERT_EQUAL_MESSAGE(0, homing::runs, way.name);
    }
}

// With no Wi-Fi, Update shows the setup page under its own name. A drawing gives
// way to it, and leaving it starts no homing either. A request to pair is
// refused while something plays, and from the menu it only says what is missing.
void test_the_setup_pages_keep_the_home() {
    struct Page {
        const char *target, *state;
        bool refusedInPlay;
    };
    const Page pages[] = {
        {"wifi", "wifi.idle", false}, {"pairing", "pairing.failed", true}, {"update", "update.wifi.idle", false}};
    for (const Page &page : pages) {
        for (const char *next : {"menu", "strokeEngine", "streaming"}) {
            inTheMenu();
            WiFiClass::online = false;
            EXPECT("ok", target("streaming"));
            fake::drawing = true;
            if (page.refusedInPlay) {
                EXPECT("busy", target(page.target));
                TEST_ASSERT_TRUE_MESSAGE(fake::drawing, page.target);
                EXPECT("ok", target("menu"));
            }
            EXPECT("ok", target(page.target));
            EXPECT(page.state, where());
            EXPECT("ok", target(next));
            EXPECT(std::string(next) + ".idle", where());
            TEST_ASSERT_TRUE_MESSAGE(calibration.isHomed, page.target);
            TEST_ASSERT_EQUAL_MESSAGE(0, homing::runs, page.target);
        }
    }
}

// The stops that take the home on purpose still do.
void test_an_emergency_stop_in_a_drawing_drops_the_home() {
    EXPECT("ok", target("streaming"));
    fake::drawing = true;
    EXPECT("ok", target("emergencyStop"));
    EXPECT("menu.idle", where());
    TEST_ASSERT_FALSE(calibration.isHomed);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_leaving_a_drawing_keeps_the_home);
    RUN_TEST(test_the_setup_pages_keep_the_home);
    RUN_TEST(test_an_emergency_stop_in_a_drawing_drops_the_home);
    return UNITY_END();
}
