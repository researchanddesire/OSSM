// An app's speed limit across the start of a mode (rad-app#3770).
//
// The three reset actions a mode starts with run here as they are in the
// firmware: ossm/state/actions.cpp is compiled below, with the pages, the
// motor and the radio it also reaches left out.

#include "services/motorSafety.h"  // before Arduino's abs()

#include <Arduino.h>
#include <ArduinoFake.h>
#include <unity.h>

#include <optional>
#include <string>

#include "app_speed.h"
#include "guard_logic.h"

// ---------------------------------------------------------------------------
// What actions.cpp includes and these tests do without.
// ---------------------------------------------------------------------------
#define OSSM_STATE_ACTIONS_H
#define OSSM_HOMING_HOMING_H
#define OSSM_MENU_MENU_H
#define OSSM_PAGES_ERROR_H
#define OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_HELLO_H
#define OSSM_PAGES_HELP_H
#define OSSM_PAGES_PREFLIGHT_H
#define OSSM_PAGES_UPDATE_H
#define OSSM_PAGES_WIFI_H
#define OSSM_STATE_BLUETOOTH_H
#define OSSM_STATE_GUARDS_H
#define OSSM_PATTERN_CONTROLS_PATTERN_CONTROLS_H
#define OSSM_PLAY_CONTROLS_PLAY_CONTROLS_H
#define OSSM_SIMPLE_PENETRATION_H
#define OSSM_STREAMING_H
#define OSSM_STROKE_ENGINE_STROKE_ENGINE_H
#define LOCKBOX_MQTT_H
#define OSSM_NIMBLE_H
#define OSSM_SOFTWARE_ENCODER_H
#define SOFTWARE_STEPPER_H
#define OSSM_WM_H
#define RANDOM_H
#define STROKE_ENGINE_HELPER_H

enum PlayControls { STROKE, DEPTH, SENSATION, BUFFER, FORCE };

struct HomingPassDone {
    homing_session::Ticket ticket;
};
struct HomingFailed {
    homing_session::Ticket ticket;
    const char *message;
};

namespace pages {
void drawHello() {}
void drawHoming() {}
void drawPreflight() {}
void drawHelp() {}
void drawErrorHelp() {}
void drawWiFi() {}
void drawPairingWiFi() {}
void drawUpdateWiFi() {}
void drawUpdate() {}
void drawNoUpdate() {}
void drawUpdating() {}
void drawUpdateFailed() {}
void drawUpdateAvailable() {}
void drawError() {}
void checkPairing() {}
void drawPairingSuccess() {}
void drawPairingFailed() {}
}  // namespace pages
namespace homing {
void startHoming() {}
void startSecondHoming(homing_session::Ticket) {}
bool hasTaskCreationFailed() { return false; }
}  // namespace homing
namespace menu {
void drawMenu() {}
void noteModeHoming(int, bool) {}
}  // namespace menu
namespace play_controls {
void drawPlayControls() {}
}
namespace pattern_controls {
void drawPatternControls() {}
}
namespace simple_penetration {
void startSimplePenetration() {}
}
namespace streaming {
void startStreaming() {}
}
namespace stroke_engine {
void startStrokeEngine() {}
}
namespace forceLimit {
bool available() { return false; }
void restart() {}
void rest() {}
}  // namespace forceLimit

int ossmGetMenuOption() { return 0; }
bool ossmPressedOnDevice() { return false; }
bool motorHomingTicketCurrent(MotorHomingTicket) { return true; }
bool completeMotorHomingSession(MotorHomingTicket) { return true; }
void cancelMotorHomingSession() {}

struct {
    void setBoundaries(long, long, bool) {}
    void setAcceleration(unsigned long) {}
    void setEncoderValue(long) {}
} encoder;
struct {
    void resetSettings() {}
} wm;
struct {
    void restart() {}
} fakeEsp;
#define ESP fakeEsp
String sessionId;
String uuid() { return ""; }

// The speed_limit setting (services/board.cpp).
bool USE_SPEED_KNOB_AS_LIMIT = true;
void resetSpeedForModeStart();

#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/state/actions.cpp"

ErrorState errorState;
CalibrationState calibration;
NetworkStatus networkStatus;
SessionState session;

// nimble.cpp, without the radio's lock and its lost-link ramp.
void resetSpeedForModeStart() { startModeSpeed(USE_SPEED_KNOB_AS_LIMIT); }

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
    appSpeedLimit.menuRequested(connection);
}

// What the play page and the pattern page make of the knob.
float speedAt(float knob) {
    return app_speed::asked(knob, settings.speedBLE, USE_SPEED_KNOB_AS_LIMIT,
                            wasLastSpeedCommandFromBLE());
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
};
void fresh(bool knobInCharge) {
    settings = {};
    bleState = {};
    appSpeedLimit = {};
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
// OSSM must not find a dead knob, and still has the limit.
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

void test_another_apps_stop_leaves_the_limit_alone() {
    app_speed::Limit limit;
    limit.set(app, 40, true);
    limit.set(remote, 0, true);
    TEST_ASSERT_EQUAL_FLOAT(0, *limit.atModeStart(true));
    limit.menuRequested(app);  // not the one that sent the 0
    TEST_ASSERT_EQUAL_FLOAT(0, *limit.atModeStart(true));
    limit.menuRequested(remote);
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
// The speed both pages ask for
// ---------------------------------------------------------------------------

void test_asked_speed() {
    using app_speed::asked;
    TEST_ASSERT_EQUAL_FLOAT(70, asked(70, std::nullopt, true, true));
    TEST_ASSERT_EQUAL_FLOAT(70, asked(70, std::nullopt, false, true));
    TEST_ASSERT_EQUAL_FLOAT(35, asked(70, 50, true, true));
    TEST_ASSERT_EQUAL_FLOAT(35, asked(70, 50, true, false));
    TEST_ASSERT_EQUAL_FLOAT(50, asked(70, 50, false, true));
    // The knob was turned down and has the speed: the pattern page used to
    // jump back to the app's.
    TEST_ASSERT_EQUAL_FLOAT(20, asked(20, 50, false, false));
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
    RUN_TEST(test_another_apps_stop_leaves_the_limit_alone);
    RUN_TEST(test_the_firmwares_own_zero_is_not_taken_for_a_limit);
    RUN_TEST(test_a_speed_never_survives_the_start);
    RUN_TEST(test_a_mode_a_remote_opens_starts_as_before);
    RUN_TEST(test_a_speed_does_not_turn_into_a_limit);
    RUN_TEST(test_a_limit_does_not_turn_into_a_speed);
    RUN_TEST(test_asked_speed);
    return UNITY_END();
}
