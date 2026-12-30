// What the OSSM does with a request over RAD BLE in the state it is in.

#include "firmware.h"

#include <unity.h>

namespace {

constexpr float railSteps = 8000;
constexpr uint16_t client = 3;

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
    fake::drawing = fake::ownDrawing = fake::braking = fake::hot = false;
    fake::knobDown = true;
    linkIsGone = false;
    fake::stop = driveGuard::Stop::None;
    homing::runs = 0;
    // motorMotion.cpp: the pulses that wait in the queue go with the stop, and
    // the OSSM no longer knows where the carriage is.
    whenTheMotorStops = [] {
        if (fake::drawing) calibration.isHomed = false;
        fake::drawing = false;
    };
    machine->set_current_states("menu.idle"_s);
    static NimBLEServer server;
    server.connected = 1;
    pServer = &server;
    static NimBLECharacteristic state;
    pStateCharacteristic = &state;
}

// A drawing that is saved on the OSSM, and the double press that starts it
// (main.cpp).
void saveADrawing() {
    static constexpr char samples[] = "00081b335a8ee4ffffc4a75d3c3c1603";
    streaming::SavedPattern wave;
    TEST_ASSERT_TRUE(streaming::makeSavedPattern(wave, samples, sizeof(samples) - 1, 1800));
    bool written = false;
    streaming::storePatternInMenu({wave, written, 0, "Wave", 4});
    TEST_ASSERT_TRUE(written);
}
void pressTwice() {
    if (where() == "streaming.idle") streaming::toggleWiredPattern();
}

// The last link drops, and with it the client that drives.
void dropTheLink() {
    NimBLEConnInfo link{client};
    linkIsGone = true;
    pServer->connected = 0;
    static_cast<NimBLEServerCallbacks &>(serverCallbacks).onDisconnect(pServer, link, 0);
}

// One turn of the loop that looks after the links and the older commands.
void bleLoopTurn() {
    try {
        nimbleLoop(pServer);
    } catch (const TurnOver &) {
    }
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
        {"the motor is too hot", [] {
             fake::stop = driveGuard::Stop::CoolDown;
             pages::endPlayForDriveGuard();
         }},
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

// The client that drives is gone. A drawing brakes along its path first, one that
// was started on the OSSM itself too, and the menu opens after that.
void test_a_lost_client_ends_a_drawing_along_its_path() {
    struct Way {
        const char *name;
        void (*lose)();
    };
    const Way ways[] = {
        {"the link drops", dropTheLink},
        {"its lease runs out", [] { stopForExpiredLease(client); }},
    };
    for (const Way &way : ways) {
        for (const bool own : {false, true}) {
            const std::string what = std::string(way.name) + (own ? ", the OSSM's own drawing" : ", its drawing");
            inTheMenu();
            EXPECT("ok", target("streaming"));
            fake::drawing = true;
            fake::ownDrawing = own;
            way.lose();
            TEST_ASSERT_TRUE_MESSAGE(fake::braking, what.c_str());
            bleLoopTurn();
            TEST_ASSERT_EQUAL_STRING_MESSAGE("streaming.idle", where().c_str(), what.c_str());
            streaming::cancelDrawnPattern();  // the brake is over
            bleLoopTurn();
            TEST_ASSERT_EQUAL_STRING_MESSAGE("menu.idle", where().c_str(), what.c_str());
            TEST_ASSERT_TRUE_MESSAGE(calibration.isHomed, what.c_str());
        }
    }
}

// The menu opens a moment after that brake. A press in between starts nothing.
void test_nothing_starts_by_hand_before_the_menu_of_a_lost_client() {
    saveADrawing();
    EXPECT("ok", target("streaming"));
    pressTwice();
    TEST_ASSERT_TRUE(fake::drawing);
    dropTheLink();
    pressTwice();
    streaming::cancelDrawnPattern();  // the brake is over
    pressTwice();
    TEST_ASSERT_FALSE(fake::drawing);
    bleLoopTurn();
    EXPECT("menu.idle", where());
    // From there the OSSM's drawing starts by hand as ever.
    EXPECT("ok", target("streaming"));
    pressTwice();
    TEST_ASSERT_TRUE(fake::drawing);
}

// The page that has ended the drawing meanwhile stays.
void test_the_menu_of_a_lost_client_closes_no_other_page() {
    EXPECT("ok", target("streaming"));
    fake::drawing = true;
    dropTheLink();
    fake::stop = driveGuard::Stop::CoolDown;
    pages::endPlayForDriveGuard();
    EXPECT("coolDown.idle", where());
    bleLoopTurn();
    EXPECT("coolDown.idle", where());
}

// What the lost client still had under way takes no motion over.
void test_the_menu_opens_after_a_late_request_of_a_lost_client() {
    EXPECT("ok", target("streaming"));
    fake::drawing = true;
    dropTheLink();
    noteBleMotionCommand(client, "set:speed:40");
    streaming::cancelDrawnPattern();  // the brake is over
    bleLoopTurn();
    EXPECT("menu.idle", where());
}

// The stops that take the home on purpose still do.
void test_an_emergency_stop_in_a_drawing_drops_the_home() {
    EXPECT("ok", target("streaming"));
    fake::drawing = true;
    EXPECT("ok", target("emergencyStop"));
    EXPECT("menu.idle", where());
    TEST_ASSERT_FALSE(calibration.isHomed);
}

// A motor that is too hot takes no mode, as for the older commands: play would
// end again at once.
void test_no_mode_starts_while_the_motor_cools_down() {
    forceLimit::hatInstalled = true;
    for (const char *mode : {"simplePenetration", "strokeEngine", "streaming", "warmUp"}) {
        inTheMenu();
        fake::hot = true;
        EXPECT("invalid_state", target(mode));
        EXPECT("menu.idle", where());
        // The page that says so stays up as well.
        stateMachine->set_current_states("coolDown.idle"_s);
        EXPECT("invalid_state", target(mode));
        EXPECT("coolDown.idle", where());
        EXPECT("ok", target("menu"));
        fake::hot = false;
        EXPECT("ok", target(mode));
        TEST_ASSERT_TRUE_MESSAGE(remote_request::isPlayMode(where()), mode);
    }
    forceLimit::hatInstalled = false;
}

// Warm Up is Stroke Engine with a limit to start with. Each of the two opens
// from the other one afresh, and stays when it is open already.
void test_stroke_engine_and_warm_up_open_from_each_other() {
    forceLimit::hatInstalled = true;
    for (const bool knobDown : {true, false}) {
        inTheMenu();
        fake::knobDown = knobDown;
        const std::string open = knobDown ? "strokeEngine.idle" : "strokeEngine.preflight";
        EXPECT("ok", target("warmUp"));
        EXPECT(open, where());
        TEST_ASSERT_TRUE(session.warmUp);
        EXPECT("ok", target("strokeEngine"));
        EXPECT(open, where());
        TEST_ASSERT_FALSE(session.warmUp);
        if (knobDown) TEST_ASSERT_EQUAL_INT(force_limit::offPercent, settings.force);
        settings.force = 40;  // of the session that plays
        EXPECT("ok", target("strokeEngine"));
        TEST_ASSERT_EQUAL_INT(40, settings.force);
        EXPECT("ok", target("warmUp"));
        EXPECT(open, where());
        TEST_ASSERT_TRUE(session.warmUp);
        TEST_ASSERT_TRUE(calibration.isHomed);
    }
    forceLimit::hatInstalled = false;
}

// With the knob up a mode waits on the page that asks to turn it down, and
// only the knob ends that page (pages/preflight.cpp).
void test_only_the_knob_ends_the_page_that_asks_for_it() {
    for (const char *mode : {"simplePenetration", "strokeEngine", "streaming"}) {
        inTheMenu();
        fake::knobDown = false;
        EXPECT("ok", target(mode));
        EXPECT(std::string(mode) + ".preflight", where());
        EXPECT("invalid_state", send("event.emit", "event.done"));
        EXPECT(std::string(mode) + ".preflight", where());
        stateMachine->process_event(Done{});
        EXPECT(std::string(mode) + ".idle", where());
    }
    // The other pages that end with this event still do.
    stateMachine->set_current_states("wifi.idle"_s);
    EXPECT("ok", send("event.emit", "event.done"));
    EXPECT("menu.idle", where());
}

// The library asks before it renames the OSSM or changes its network, which it
// does by itself.
void test_the_name_and_the_network_wait_for_the_end_of_a_mode() {
    struct {
        const char *operation, *path;
    } const writes[] = {{"wifi.configure", ""},
                        {"wifi.connect", ""},
                        {"wifi.forget", ""},
                        {"setting.write", "device.name"},
                        {"setting.reset", "device.name"}};
    const auto ask = [](const char *operation, const char *path) -> std::string {
        const auto answer = authorizeRadBle({1, operation, path, 7, true}, nullptr);
        return answer.ok ? "ok" : answer.code.c_str();
    };
    for (const auto &write : writes) {
        inTheMenu();
        EXPECT("ok", ask(write.operation, write.path));
        stateMachine->set_current_states("strokeEngine.idle"_s);
        EXPECT("invalid_state", ask(write.operation, write.path));
        stateMachine->set_current_states("homing.forward"_s);
        EXPECT("invalid_state", ask(write.operation, write.path));
        stateMachine->set_current_states("beltTension.idle"_s);
        EXPECT("invalid_state", ask(write.operation, write.path));
        EXPECT("ok", ask("setting.read", "device.name"));
        EXPECT("ok", ask("wifi.scan", ""));
    }
    inTheMenu();
    fake::joining = true;
    EXPECT("invalid_state", ask("wifi.scan", ""));
    EXPECT("invalid_state", ask("wifi.configure", ""));
    EXPECT("ok", ask("setting.write", "device.name"));
    fake::joining = false;
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_leaving_a_drawing_keeps_the_home);
    RUN_TEST(test_the_setup_pages_keep_the_home);
    RUN_TEST(test_a_lost_client_ends_a_drawing_along_its_path);
    RUN_TEST(test_nothing_starts_by_hand_before_the_menu_of_a_lost_client);
    RUN_TEST(test_the_menu_of_a_lost_client_closes_no_other_page);
    RUN_TEST(test_the_menu_opens_after_a_late_request_of_a_lost_client);
    RUN_TEST(test_an_emergency_stop_in_a_drawing_drops_the_home);
    RUN_TEST(test_no_mode_starts_while_the_motor_cools_down);
    RUN_TEST(test_stroke_engine_and_warm_up_open_from_each_other);
    RUN_TEST(test_only_the_knob_ends_the_page_that_asks_for_it);
    RUN_TEST(test_the_name_and_the_network_wait_for_the_end_of_a_mode);
    return UNITY_END();
}
