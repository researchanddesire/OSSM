// An app's speed limit across the start of a mode (rad-app#3770).
//
// The reset actions every mode starts with run here as they are in the
// firmware: ossm/state/actions.cpp is compiled below, with the pages, the
// motor and the radio it also reaches left out.

#include "support/firmware_actions.h"

#include <ArduinoFake.h>
#include <unity.h>

#include <optional>
#include <string>

#include "app_speed.h"
#include "guard_logic.h"
#include "knob_limit.h"

#define OSSM_STATE_ACTIONS_H
#define OSSM_STATE_BLUETOOTH_H
#define OSSM_STATE_STATE_H
#define OSSM_PATTERN_CONTROLS_PATTERN_CONTROLS_H
#define OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
namespace menu {
void drawMenu() {}
}
namespace play_controls {
void drawPlayControls() {}
void togglePointsKnob() {}
float knobValue(PlayControls) { return 0; }
}
namespace pattern_controls {
void drawPatternControls() {}
}
Menu ossmGetMenuOption() { return Menu::StrokeEngine; }

// The speed_limit setting (services/board.cpp).
bool USE_SPEED_KNOB_AS_LIMIT = true;
struct States {
    template <class Visit>
    void visit_current_states(Visit) {}
} *stateMachine = nullptr;
#include "../../src/ossm/state/ble.cpp"
#include "services/communication/app_speed_command.h"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/state/actions.cpp"

ErrorState errorState;
CalibrationState calibration;
NetworkStatus networkStatus;
SessionState session;

// nimble.cpp, without the radio's lock and its lost-link ramp.
// `handHolds`: the person turned the knob down while a controller drove.
bool handHolds = false;
void resetSpeedForModeStart() {
    startModeSpeed(USE_SPEED_KNOB_AS_LIMIT, knob_limit::opensAtControllerZero(USE_SPEED_KNOB_AS_LIMIT, handHolds));
}
void noteMenuOpened() { appSpeedLimit.menuOpened(); }

namespace {
constexpr uint16_t app = 1;
constexpr uint16_t remote = 2;

// What nimble.cpp does with a speed that arrives on a connection.
void send(uint16_t connection, float percent) {
    appSpeedLimit.set(connection, percent, USE_SPEED_KNOB_AS_LIMIT);
    writeBleSpeed(percent, true);
}
void stop(uint16_t connection) {
    send(connection, 0);
    appSpeedLimit.stopRequested(connection);
}

// What the play page and the pattern page make of the knob.
float speedAt(float knob) {
    return knob_limit::machineSpeed({
        .knob = knob,
        .asked = settings.speedBLE,
        .capped = USE_SPEED_KNOB_AS_LIMIT,
        .heldLevel = std::nullopt,
        .controllerSpokeLast = wasLastSpeedCommandFromBLE(),
    });
}

struct Mode {
    const char *name;
    void (*open)();
};
const Mode modes[] = {
    {"Stroke Engine", ossmResetSettingsStrokeEngine},
    {"Warm Up Mode", [] { ossmArmWarmUp(); ossmResetSettingsStrokeEngine(); }},
    {"Simple Penetration", ossmResetSettingsSimplePen},
    {"Streaming", ossmResetSettingsStreaming},
    {"Pressure Hold", ossmResetSettingsPressureHold},
    {"Teach", ossmStartTeach},
    {"Find Depth", ossmStartFindDepth},
};
void fresh(bool knobInCharge) {
    settings = {};
    bleState = {};
    appSpeedLimit = {};
    handHolds = false;
    USE_SPEED_KNOB_AS_LIMIT = knobInCharge;
}
template <class Test>
void inEveryMode(bool knobInCharge, Test test) {
    for (const Mode &mode : modes) {
        fresh(knobInCharge);
        test(mode);
    }
}
}  // namespace

void setUp() {
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysReturn(0);
    fresh(true);
}
void tearDown() {}

// ---------------------------------------------------------------------------
// With the knob in charge
// ---------------------------------------------------------------------------

void test_a_limit_set_in_the_menu_holds_after_the_start() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        settings.speed = 25;  // left over from the mode before
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, settings.speed, mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(0), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(20, speedAt(50), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

void test_the_limit_holds_from_one_mode_to_the_next() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        for (const Mode &earlier : modes) earlier.open();
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

void test_sending_the_limit_again_after_the_start_changes_nothing() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        mode.open();
        send(app, 40);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(0), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

void test_without_an_app_the_knob_has_its_whole_range() {
    inEveryMode(true, [](const Mode &mode) {
        mode.open();
        TEST_ASSERT_FALSE_MESSAGE(settings.speedBLE.has_value(), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(100, speedAt(100), mode.name);
    });
}

void test_the_limit_ends_with_the_connection_of_its_app() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        appSpeedLimit.left(remote);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
        appSpeedLimit.left(app);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(100, speedAt(100), mode.name);
    });
}

void test_a_limit_of_zero_set_in_the_menu_holds_too() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 0);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(100), mode.name);
        send(app, 30);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(30, speedAt(100), mode.name);
    });
}

// An app's Stop is speed 0 and then the menu. The next mode started on the
// OSSM must not find a dead knob, and still has the limit. For the other ways
// out of a mode see test_state_machine.
void test_a_stop_is_not_a_limit_of_zero() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        mode.open();
        stop(app);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
        stop(app);
        stop(app);  // pressed again in the menu
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
    inEveryMode(true, [](const Mode &mode) {
        stop(app);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(100, speedAt(100), mode.name);
    });
}

// The machine ignores a value the parser refuses, and it reads as 0 there.
void test_a_refused_value_is_no_limit() {
    inEveryMode(true, [](const Mode &mode) {
        noteAppCommand(app, "set:speed:40", true);
        for (const char *refused : {"set:speed:101", "set:speed:-1", "set:speed:", "set:speed:4x", "set:speed:040"})
            noteAppCommand(app, refused, true);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
        noteAppCommand(app, "set:speed:0", true);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(100), mode.name);
        noteAppCommand(app, "go:menu", true);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

void test_another_apps_stop_leaves_the_limit_alone() {
    app_speed::Limit limit;
    limit.set(app, 40, true);
    limit.set(remote, 0, true);
    TEST_ASSERT_EQUAL_FLOAT(0, *limit.atModeStart(true));
    limit.stopRequested(app);  // not the one that sent the 0
    TEST_ASSERT_EQUAL_FLOAT(0, *limit.atModeStart(true));
    limit.stopRequested(remote);
    TEST_ASSERT_EQUAL_FLOAT(40, *limit.atModeStart(true));
    limit.set(remote, 0, true);
    limit.left(remote);
    TEST_ASSERT_EQUAL_FLOAT(40, *limit.atModeStart(true));
}

// A safety fault and the ramp of a lost remote write 0 without any app
// having asked for it.
void test_the_firmwares_own_zero_is_not_taken_for_a_limit() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        mode.open();
        settings.speedBLE = 0;
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

// ---------------------------------------------------------------------------
// Without the knob: the app's value is the speed itself
// ---------------------------------------------------------------------------

void test_a_speed_never_survives_the_start() {
    inEveryMode(false, [](const Mode &mode) {
        send(app, 60);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(60, speedAt(0), mode.name);
        mode.open();
        TEST_ASSERT_FALSE_MESSAGE(settings.speedBLE.has_value(), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, settings.speed, mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(0), mode.name);
    });
}

// A remote opens the mode over Bluetooth: it starts at Bluetooth speed 0,
// wherever the knob is, and runs at what the remote sends next.
void test_a_mode_a_remote_opens_starts_as_before() {
    inEveryMode(false, [](const Mode &mode) {
        send(remote, 60);
        bleState.startingUnderBluetoothSpeed =
            guard_logic::startsUnderBluetoothSpeed(true, USE_SPEED_KNOB_AS_LIMIT);
        mode.open();
        bleState.startingUnderBluetoothSpeed = false;
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, settings.speed, mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(80), mode.name);
        send(remote, 35);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(35, speedAt(80), mode.name);
    });
}

// The RAD App drives with the setting off and puts it back on when it is
// done. What it drove with was never a limit.
void test_a_speed_does_not_turn_into_a_limit() {
    inEveryMode(false, [](const Mode &mode) {
        mode.open();
        send(app, 70);
        stop(app);
        USE_SPEED_KNOB_AS_LIMIT = true;
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(100, speedAt(100), mode.name);
    });
}

// And a limit does not turn into a speed.
void test_a_limit_does_not_turn_into_a_speed() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        mode.open();
        USE_SPEED_KNOB_AS_LIMIT = false;  // a remote connects and takes over
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(0), mode.name);
        mode.open();
        TEST_ASSERT_FALSE_MESSAGE(settings.speedBLE.has_value(), mode.name);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(0), mode.name);
    });
}

// ---------------------------------------------------------------------------
// The limit of an app, and the knob's cap that a controller switched off
// (knob_limit.h)
// ---------------------------------------------------------------------------

// A controller that drove without the cap has gone while its drawing still
// brakes: the cap comes back only once that stands. What the next app sends
// until then is already a limit, as nimble.cpp's knobInChargeLocked() has it.
void test_a_limit_sent_while_the_cap_comes_back_holds() {
    inEveryMode(false, [](const Mode &mode) {
        knob_limit::Requests requests;
        TEST_ASSERT_TRUE(requests.switchOff(remote));
        TEST_ASSERT_FALSE(requests.comingBack());
        appSpeedLimit.left(remote);
        requests.disconnected(remote);
        TEST_ASSERT_TRUE(requests.comingBack());
        appSpeedLimit.set(app, 40, USE_SPEED_KNOB_AS_LIMIT || requests.comingBack());
        writeBleSpeed(40, true);
        TEST_ASSERT_TRUE(requests.comesBack());
        TEST_ASSERT_FALSE(requests.comingBack());
        USE_SPEED_KNOB_AS_LIMIT = true;
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

// The person holds a controller back with the knob, and the mode opens again:
// the speed the controller had is no limit and no speed any more. The mode
// waits at the controller's zero, wherever the knob is by then, and once the
// controller asks again, it only gets less.
void test_a_controller_held_back_by_the_knob_leaves_no_limit_behind() {
    inEveryMode(false, [](const Mode &mode) {
        send(remote, 60);
        handHolds = true;
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedAt(80), mode.name);
        send(remote, 60);
        const float held = knob_limit::machineSpeed({
            .knob = 50, .asked = settings.speedBLE, .capped = false, .heldLevel = 50.0f, .controllerSpokeLast = true});
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(30, held, mode.name);
    });
}

// With the cap on, the knob is the person's own speed: a mode that opens after
// they turned it down must not find it dead.
void test_a_hand_on_the_knob_is_no_limit_of_zero() {
    inEveryMode(true, [](const Mode &mode) {
        send(app, 40);
        handHolds = true;
        mode.open();
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(40, speedAt(100), mode.name);
    });
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_a_limit_set_in_the_menu_holds_after_the_start);
    RUN_TEST(test_the_limit_holds_from_one_mode_to_the_next);
    RUN_TEST(test_sending_the_limit_again_after_the_start_changes_nothing);
    RUN_TEST(test_without_an_app_the_knob_has_its_whole_range);
    RUN_TEST(test_the_limit_ends_with_the_connection_of_its_app);
    RUN_TEST(test_a_limit_of_zero_set_in_the_menu_holds_too);
    RUN_TEST(test_a_stop_is_not_a_limit_of_zero);
    RUN_TEST(test_a_refused_value_is_no_limit);
    RUN_TEST(test_another_apps_stop_leaves_the_limit_alone);
    RUN_TEST(test_the_firmwares_own_zero_is_not_taken_for_a_limit);
    RUN_TEST(test_a_speed_never_survives_the_start);
    RUN_TEST(test_a_mode_a_remote_opens_starts_as_before);
    RUN_TEST(test_a_speed_does_not_turn_into_a_limit);
    RUN_TEST(test_a_limit_does_not_turn_into_a_speed);
    RUN_TEST(test_a_limit_sent_while_the_cap_comes_back_holds);
    RUN_TEST(test_a_controller_held_back_by_the_knob_leaves_no_limit_behind);
    RUN_TEST(test_a_hand_on_the_knob_is_no_limit_of_zero);
    return UNITY_END();
}
