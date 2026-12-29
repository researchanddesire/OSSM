// The firmware's own state machine with its own actions, the play page and the
// pattern page (rad-app#2972, rad-app#3770).
//
// An action runs with the state machine's lock held. While it waits, a long
// press, a menu request and the stop after a lost connection wait too, so no
// action may wait while the machine can move.

#include "ossm/streaming/drawn_pattern.h"  // before Arduino's min()
#include "streaming_logic.h"
#include "ossm/streaming/saved_pattern.h"
#include "support/firmware_actions.h"

#include <ArduinoFake.h>
#include <freertos/FreeRTOS.h>
#include <unity.h>

#include <algorithm>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "encoder_click.h"
#include "ui.h"

// ---------------------------------------------------------------------------
// What the pages and the transitions reach besides the actions.
// ---------------------------------------------------------------------------
#define OSSM_SOFTWARE_BOARD_H
#define OSSM_SOFTWARE_DISPLAY_H
#define OSSM_SOFTWARE_ANALOG_H
#define OSSM_HEADERBAR_H
#define OSSM_STATE_STATE_H
#define OSSM_SOFTWARE_FORMAT_H
#define OSSM_SOFTWARE_PINS_CPP

bool memoryFree = true;
int waits = 0;
std::vector<std::string> tasks;  // every one that was created
std::function<void()> lastPage;
TaskHandle_t currentTask = nullptr;
BaseType_t xTaskCreatePinnedToCore(TaskFunction_t run, const char *name, uint32_t, void *context,
                                   UBaseType_t, TaskHandle_t *handle, BaseType_t) {
    TEST_ASSERT_NOT_NULL(context);
    if (!memoryFree) return 0;
    tasks.push_back(name);
    *handle = context;
    lastPage = [run, context] {
        currentTask = context;
        run(context);
    };
    return pdPASS;
}

bool USE_SPEED_KNOB_AS_LIMIT = true;
float knob = 0;
float pollSpeedKnobPercent() { return knob; }
EncoderClick encoderClick;
bool showHeaderIcons = true;
String formatTime(unsigned int) { return ""; }
String formatDistance(double) { return ""; }

// services/display.cpp, with a picture that nobody sees.
SemaphoreHandle_t displayMutex;
struct Picture {
    Picture() {
        u8g2_Setup_ssd1306_128x64_noname_f(&u8g2, U8G2_R0, bus, bus);
        u8g2_InitDisplay(&u8g2);
    }
    u8g2_t *getU8g2() { return &u8g2; }
    static uint8_t bus(u8x8_t *, uint8_t, uint8_t, void *) { return 1; }
    u8g2_t u8g2;
} display;
uint32_t claims = 0;
int pictures = 0;
uint32_t claimScreen() { return ++claims; }
bool ownsScreen(uint32_t claim) { return claim == claims; }
void flushDisplay() { ++pictures; }

namespace forceLimit {
float scale = 1;
float speedScale() { return scale; }
int takePeakPercent() { return 0; }
}  // namespace forceLimit

namespace menu {
struct WiredPatternChoice {};
void drawMenu() { claimScreen(); }
void drawSavedPatterns() {}
bool confirmSavedPattern() { return false; }
}  // namespace menu

Menu chosen = Menu::StrokeEngine;
Menu ossmGetMenuOption() { return chosen; }
bool knobDown = true;

namespace guards {
constexpr auto currentSafetyFault = [](const MotorSafetyFault &) { return true; };
constexpr auto isStrokeTooShort = [] { return false; };
constexpr auto isOption = [](Menu option) { return [option] { return chosen == option; }; };
constexpr auto isPreflightSafe = [] { return knobDown; };
constexpr auto isNotHomed = [] { return false; };
constexpr auto isOnline = [] { return false; };
constexpr auto needsWifi = [] { return false; };
constexpr auto setupLocked = [] { return false; };
constexpr auto windowPaired = [](const PairingEnded &event) { return event.paired; };
constexpr auto windowFailed = [](const PairingEnded &event) { return !event.paired; };
}  // namespace guards

#include "ossm/state/machine.h"

using Machine = sml::sm<OSSMStateMachine, sml::testing>;
Machine *stateMachine = nullptr;

#include "../../src/ossm/state/ble.cpp"
#include "services/communication/app_speed_command.h"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/state/actions.cpp"

namespace pages {
bool endPlayForDriveGuard() { return false; }
}
#define ESP_LOGW(tag, format, ...)
#undef min
#undef max
#undef round
#include "../../src/ossm/pattern_controls/pattern_controls.cpp"
#include "../../src/ossm/play_controls/play_controls.cpp"
#include "../../src/services/pageTask.cpp"

ErrorState errorState;
CalibrationState calibration;
NetworkStatus networkStatus;
SessionState session;

namespace Tasks {
TaskHandle_t drawPlayControlsTaskH, drawPatternControlsTaskH;
std::atomic<mode_start::State> modeStart{mode_start::State::Ready};
}  // namespace Tasks

namespace streaming {
DrawnWindowEdit::DrawnWindowEdit() {}
DrawnWindowEdit::~DrawnWindowEdit() {}
void DrawnWindowEdit::set(float, float) {}
bool hasSavedPattern() { return false; }
bool drawnPatternActive() { return false; }
bool patternOwnerCurrent(const PatternReferenceLost &) { return true; }
void storePatternInMenu(const SavePattern &) {}
void selectPatternInMenu(const SelectPattern &) {}
}  // namespace streaming
namespace ramp_test {
bool offered() { return false; }
void drawChooser() {}
void choose() {}
void start() {}
void skipStep() {}
}  // namespace ramp_test
void driveGuard::headerText(char *out, unsigned) { *out = 0; }
void ossmStartUpdate() {}
void ossmStartInstall() {}
void ossmOpenBluetoothPairing() {}
void ossmCloseBluetoothPairing() {}
void ossmDrawBluetoothPairing() {}
void ossmDrawForgetBluetooth() {}
void ossmForgetBluetooth() {}

// nimble.cpp, without the radio's lock and its lost-link ramp.
void resetSpeedForModeStart() { startModeSpeed(USE_SPEED_KNOB_AS_LIMIT); }
void noteMenuOpened() { appSpeedLimit.menuOpened(); }

namespace {
// Every event of these tests goes through here. A mode's own task is left out:
// asking for it may wait (Tasks::startOperation), but until that task runs
// nothing moves.
template <class Event>
void happens(const Event &event) {
    waits = 0;
    stateMachine->process_event(event);
    TEST_ASSERT_EQUAL_MESSAGE(0, waits, "an action of the state machine waited");
}
#define EXPECT_STATE(name) TEST_ASSERT_TRUE_MESSAGE(stateMachine->is(name##_s), name)
void headerBarPass() {  // components/HeaderBar.cpp, ten times a second
    play_controls::askForPageAgain();
    pattern_controls::askForPageAgain();
}

struct Mode {
    const char *name;
    Menu option;
    std::function<bool()> open;
};
const Mode modes[] = {
    {"Stroke Engine", Menu::StrokeEngine, [] { return stateMachine->is("strokeEngine.idle"_s); }},
    {"Simple Penetration", Menu::SimplePenetration, [] { return stateMachine->is("simplePenetration.idle"_s); }},
    {"Streaming", Menu::Streaming, [] { return stateMachine->is("streaming.idle"_s); }},
};
const Mode &strokeEngine = modes[0];

void start(const Mode &mode) {
    EXPECT_STATE("menu.idle");
    chosen = mode.option;
    happens(ButtonPress{});
    TEST_ASSERT_TRUE_MESSAGE(mode.open(), mode.name);
}

constexpr uint16_t app = 1;
void send(const char *command) {  // nimble.cpp and OSSM::ble_click
    noteAppCommand(app, command, USE_SPEED_KNOB_AS_LIMIT);
    const auto parsed = commandFromString(command);
    if (parsed.command == Commands::setSpeed) writeBleSpeed(parsed.value, true);
}
// What is left of a knob turned all the way up.
float speedOfFullKnob() {
    return app_speed::asked(100, settings.speedBLE, USE_SPEED_KNOB_AS_LIMIT, wasLastSpeedCommandFromBLE());
}

// Runs the page that was opened last, the real task, until the last step is
// done. Each step happens after ten passes of its loop, and ten more follow.
using Steps = std::vector<std::function<void()>>;
struct PageLeft {};
std::function<void()> onPass;
unsigned long nowMs = 0;
void runPage(const Steps &steps) {
    int passes = 0;
    size_t next = 0;
    onPass = [&] {
        nowMs += 8;
        if (++passes % 10 != 0) return;
        if (next == steps.size()) throw PageLeft{};
        steps[next++]();
    };
    try {
        lastPage();
        TEST_FAIL_MESSAGE("the page ended by itself");
    } catch (const PageLeft &) {
    }
    onPass = nullptr;
}
std::function<void()> turnKnob(float to) { return [to] { knob = to; }; }
#define EXPECT_SPEED(percent) TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.01, percent, settings.speed, "speed")

void inTheMenu() {
    static std::optional<Machine> machine;
    machine.emplace();
    stateMachine = &*machine;
    settings = {};
    bleState = {};
    appSpeedLimit = {};
    memoryFree = true;
    knob = 0;
    machine->set_current_states("menu.idle"_s);
    EXPECT_STATE("menu.idle");
    tasks.clear();
    pictures = 0;
}
}  // namespace

void setUp() {
    ArduinoFakeReset();
    fakeit::When(Method(ArduinoFake(), millis)).AlwaysDo([] { return nowMs; });
    USE_SPEED_KNOB_AS_LIMIT = true;
    inTheMenu();
}
void tearDown() {}

// ---------------------------------------------------------------------------
// A page that finds no memory (rad-app#2972)
// ---------------------------------------------------------------------------

void test_no_memory_for_a_page_holds_nothing_up() {
    for (int press = 0; press < 2; ++press) {
        inTheMenu();
        start(strokeEngine);
        memoryFree = false;
        happens(DoublePress{});
        EXPECT_STATE("strokeEngine.pattern");
        // Back to the play page while the machine strokes.
        if (press == 0) happens(ButtonPress{});
        else happens(DoublePress{});
        EXPECT_STATE("strokeEngine.idle");
        // The button is held: the machine stops now, not when there is memory.
        happens(LongPress{});
        EXPECT_STATE("menu.idle");
        TEST_ASSERT_EQUAL(1, tasks.size());  // the play page the mode began with
    }
}

void test_a_page_comes_back_by_itself() {
    for (const Mode &mode : modes) {
        inTheMenu();
        memoryFree = false;
        start(mode);
        headerBarPass();
        headerBarPass();
        TEST_ASSERT_EQUAL_MESSAGE(0, tasks.size(), mode.name);
        TEST_ASSERT_GREATER_THAN_MESSAGE(0, pictures, mode.name);  // says why
        memoryFree = true;
        for (int pass = 0; pass < 3; ++pass) headerBarPass();
        TEST_ASSERT_EQUAL_MESSAGE(1, tasks.size(), mode.name);
        TEST_ASSERT_EQUAL_STRING("drawPlayControlsTask", tasks[0].c_str());
        TEST_ASSERT_TRUE_MESSAGE(ownsScreen(play_controls::page.screen()), mode.name);
    }
}

void test_the_pattern_page_and_the_way_back_too() {
    start(strokeEngine);
    memoryFree = false;
    happens(DoublePress{});
    headerBarPass();
    memoryFree = true;
    headerBarPass();
    TEST_ASSERT_EQUAL(2, tasks.size());
    TEST_ASSERT_EQUAL_STRING("drawPatternControlsTask", tasks[1].c_str());
    TEST_ASSERT_TRUE(ownsScreen(pattern_controls::page.screen()));
    memoryFree = false;
    happens(ButtonPress{});
    headerBarPass();
    memoryFree = true;
    headerBarPass();
    headerBarPass();
    TEST_ASSERT_EQUAL(3, tasks.size());
    TEST_ASSERT_EQUAL_STRING("drawPlayControlsTask", tasks[2].c_str());
}

// The menu took the screen: neither the message nor the page may follow.
void test_a_page_that_was_left_is_not_asked_for_any_more() {
    memoryFree = false;
    start(strokeEngine);
    happens(LongPress{});
    headerBarPass();
    TEST_ASSERT_EQUAL(0, pictures);
    memoryFree = true;
    headerBarPass();
    TEST_ASSERT_EQUAL(0, tasks.size());
}

// ---------------------------------------------------------------------------
// Nothing starts or speeds up by itself when a page comes late
// ---------------------------------------------------------------------------

// The memory is back, minutes later perhaps, and the page with it.
void pageComesLate() {
    headerBarPass();
    memoryFree = true;
    const size_t before = tasks.size();
    headerBarPass();
    TEST_ASSERT_EQUAL(before + 1, tasks.size());
}

void test_a_knob_turned_up_without_a_page_starts_nothing() {
    for (const Mode &mode : modes) {
        inTheMenu();
        memoryFree = false;
        start(mode);
        knob = 80;
        pageComesLate();
        runPage({[] { EXPECT_SPEED(0); knob = 50; },
                 [] { EXPECT_SPEED(0); knob = 100; },
                 [] { EXPECT_SPEED(0); knob = 0; },
                 turnKnob(30)});
        EXPECT_SPEED(30);
    }
}

void test_an_app_that_waited_starts_nothing() {
    for (const Mode &mode : modes) {
        for (float knobAt : {0, 80}) {
            inTheMenu();
            USE_SPEED_KNOB_AS_LIMIT = false;
            setBLEConnectionStatus(true);
            memoryFree = false;
            start(mode);
            knob = knobAt;
            send("set:speed:60");
            pageComesLate();
            runPage({[] { EXPECT_SPEED(0); send("set:speed:60"); },
                     [] { EXPECT_SPEED(0); send("set:speed:50"); },
                     [] { EXPECT_SPEED(50); send("set:speed:70"); }});
            EXPECT_SPEED(70);
        }
    }
}

// With the knob in charge an app's value is a limit: a lower one, a higher one,
// or the first one of an app that has just connected starts nothing.
void test_a_new_limit_starts_nothing_after_a_late_page() {
    for (const Mode &mode : modes) {
        for (const char *before : {"set:speed:60", ""}) {
            inTheMenu();
            if (*before) setBLEConnectionStatus(true);
            send(before);
            memoryFree = false;
            start(mode);
            knob = 80;
            pageComesLate();
            runPage({[] {
                         EXPECT_SPEED(0);
                         setBLEConnectionStatus(true);
                         send("set:speed:40");
                     },
                     [] { EXPECT_SPEED(0); send("set:speed:90"); },
                     [] { EXPECT_SPEED(0); send("set:speed:50"); },
                     [] { EXPECT_SPEED(0); knob = 0; },
                     turnKnob(80)});
            EXPECT_SPEED(40);
        }
    }
}

void strokesAt(float speed) {
    start(strokeEngine);
    runPage({turnKnob(speed)});
    EXPECT_SPEED(speed);
}

void test_the_way_back_from_the_pattern_page_speeds_nothing_up() {
    strokesAt(60);
    happens(DoublePress{});
    runPage({});
    memoryFree = false;
    happens(ButtonPress{});
    knob = 80;
    pageComesLate();
    EXPECT_SPEED(60);
    runPage({[] { EXPECT_SPEED(60); knob = 40; },
             [] { EXPECT_SPEED(40); knob = 70; },
             [] { EXPECT_SPEED(40); knob = 0; },
             [] { EXPECT_SPEED(0); knob = 70; }});
    EXPECT_SPEED(70);
}

// The page after the late one keeps to it too.
void test_a_late_pattern_page_speeds_nothing_up() {
    strokesAt(60);
    memoryFree = false;
    happens(DoublePress{});
    knob = 80;
    pageComesLate();
    runPage({[] { EXPECT_SPEED(60); knob = 40; }, turnKnob(70)});
    EXPECT_SPEED(40);
    happens(ButtonPress{});
    runPage({[] { EXPECT_SPEED(40); knob = 0; }, turnKnob(70)});
    EXPECT_SPEED(70);
}

// Nothing more was asked for meanwhile: the knob works at once.
void test_a_knob_left_alone_or_turned_down_goes_on_working() {
    for (float meanwhile : {60.0f, 60.6f, 20.0f, 0.0f}) {
        inTheMenu();
        strokesAt(60);
        happens(DoublePress{});
        memoryFree = false;
        happens(ButtonPress{});
        knob = meanwhile;
        pageComesLate();
        runPage({});
        EXPECT_SPEED(meanwhile);
        runPage({turnKnob(75)});
        EXPECT_SPEED(75);
    }
}

// The force can't be measured for a moment: speed 0, which ends by itself.
void test_a_force_hold_over_a_late_page_does_not_hide_the_jump() {
    for (bool pattern : {false, true}) {
        inTheMenu();
        memoryFree = pattern;
        start(strokeEngine);
        memoryFree = false;
        if (pattern) happens(DoublePress{});
        knob = 80;
        forceLimit::scale = 0;
        pageComesLate();
        runPage({[] { forceLimit::scale = 1; }});
        EXPECT_SPEED(0);
    }
}

void test_the_next_mode_starts_afresh() {
    memoryFree = false;
    start(strokeEngine);
    knob = 80;
    pageComesLate();
    runPage({});
    happens(LongPress{});
    TEST_ASSERT_NOT_EQUAL(0, speedUnreadSince.load());
    knob = 0;
    strokesAt(50);
    TEST_ASSERT_EQUAL(0, speedUnreadSince.load());
}

// ---------------------------------------------------------------------------
// An app's pause, speed 0, ends with the mode (rad-app#3770)
// ---------------------------------------------------------------------------

struct WayOut {
    const char *name;
    std::function<void()> take;
};
const WayOut waysOut[] = {
    {"long press", [] { happens(LongPress{}); }},
    // Also the stop after a lost connection, and an update over Bluetooth.
    {"menu request", [] { happens(ReturnToMenu{}); }},
    {"emergency stop", [] { happens(EmergencyStop{}); }},
    {"fault", [] { happens(MotorSafetyFault{1}); EXPECT_STATE("error.idle"); happens(MotorSafetyReviewed{}); }},
    {"homing", [] {
         happens(Home{});
         EXPECT_STATE("homing.forward");
         happens(HomingPassDone{{}, 1});
         happens(HomingPassDone{{}, 2});
     }},
    {"belt slip under a drawing", [] {
         if (stateMachine->is("streaming.idle"_s)) happens(streaming::PatternReferenceLost{1});
         else happens(LongPress{});
     }},
};

void test_a_pause_ends_with_the_mode() {
    for (const Mode &mode : modes) {
        for (const WayOut &way : waysOut) {
            for (const char *limit : {"set:speed:40", ""}) {
                inTheMenu();
                send(limit);
                start(mode);
                send("set:speed:0");
                TEST_ASSERT_EQUAL_FLOAT_MESSAGE(0, speedOfFullKnob(), mode.name);
                way.take();
                start(mode);
                TEST_ASSERT_EQUAL_FLOAT_MESSAGE(*limit ? 40 : 100, speedOfFullKnob(), way.name);
            }
        }
    }
}

void test_a_pause_on_the_pattern_page_ends_too() {
    for (const WayOut &way : waysOut) {
        inTheMenu();
        start(strokeEngine);
        happens(DoublePress{});
        send("set:speed:0");
        way.take();
        start(strokeEngine);
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(100, speedOfFullKnob(), way.name);
    }
}

// A limit of 0 set before a mode opens is meant for that mode.
void test_a_zero_set_in_the_menu_holds_for_the_next_mode() {
    send("set:speed:40");
    send("set:speed:0");
    chosen = Menu::Help;
    happens(ButtonPress{});
    EXPECT_STATE("help.idle");
    happens(ButtonPress{});
    start(strokeEngine);
    TEST_ASSERT_EQUAL_FLOAT(0, speedOfFullKnob());
    happens(LongPress{});
    start(strokeEngine);
    TEST_ASSERT_EQUAL_FLOAT(40, speedOfFullKnob());
}

void pagePaused() {
    if (onPass) onPass();
}

// ---------------------------------------------------------------------------
// The note that a mode is open (services/restartRest.h)
// ---------------------------------------------------------------------------

// Every entry of the menu that starts a mode, with the knob down and with the
// page that waits for it: noted once, and before the rod may move. The Drive
// Tuning Lab and the Ramp Test are in bench builds only.
void test_every_mode_is_noted_before_it_starts() {
    forceLimit::hatInstalled = true;
    for (const bool down : {true, false}) {
        std::vector<int> started;
        for (int option = 0; option < Menu::NUM_OPTIONS; ++option) {
            if (option == Menu::Restart) continue;
            inTheMenu();
            modeNotes = 0;
            notesAtStart.clear();
            chosen = static_cast<Menu>(option);
            knobDown = down;
            happens(ButtonPress{});
            if (notesAtStart.empty()) {
                TEST_ASSERT_EQUAL_MESSAGE(0, modeNotes, "noted without a mode");
                happens(Done{});
            }
            if (notesAtStart.empty()) continue;
            const std::string entry = "menu entry " + std::to_string(option);
            TEST_ASSERT_EQUAL_MESSAGE(1, notesAtStart.size(), entry.c_str());
            TEST_ASSERT_EQUAL_MESSAGE(1, notesAtStart[0], entry.c_str());
            TEST_ASSERT_EQUAL_MESSAGE(1, modeNotes, entry.c_str());
            started.push_back(option);
        }
        const std::vector<int> all = {Menu::SimplePenetration, Menu::StrokeEngine, Menu::Streaming,
                                      Menu::BeltTension, Menu::TensionTestSimple, Menu::WarmUp,
                                      Menu::PressureHold, Menu::Teach, Menu::FindDepth};
        TEST_ASSERT_TRUE_MESSAGE(std::is_permutation(all.begin(), all.end(), started.begin(), started.end()),
                                 "every mode was opened");
    }
    knobDown = true;
    forceLimit::hatInstalled = false;
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_no_memory_for_a_page_holds_nothing_up);
    RUN_TEST(test_a_page_comes_back_by_itself);
    RUN_TEST(test_the_pattern_page_and_the_way_back_too);
    RUN_TEST(test_a_page_that_was_left_is_not_asked_for_any_more);
    RUN_TEST(test_a_knob_turned_up_without_a_page_starts_nothing);
    RUN_TEST(test_an_app_that_waited_starts_nothing);
    RUN_TEST(test_a_new_limit_starts_nothing_after_a_late_page);
    RUN_TEST(test_the_way_back_from_the_pattern_page_speeds_nothing_up);
    RUN_TEST(test_a_late_pattern_page_speeds_nothing_up);
    RUN_TEST(test_a_knob_left_alone_or_turned_down_goes_on_working);
    RUN_TEST(test_a_force_hold_over_a_late_page_does_not_hide_the_jump);
    RUN_TEST(test_the_next_mode_starts_afresh);
    RUN_TEST(test_a_pause_ends_with_the_mode);
    RUN_TEST(test_a_pause_on_the_pattern_page_ends_too);
    RUN_TEST(test_a_zero_set_in_the_menu_holds_for_the_next_mode);
    RUN_TEST(test_every_mode_is_noted_before_it_starts);
    return UNITY_END();
}
