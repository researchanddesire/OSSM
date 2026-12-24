// The real state table (src/ossm/state/machine.h) with stand-ins for what its
// rows do. A homing is the only thing here that would move the carriage.

#include <unity.h>

#include <string>
#include <vector>

#include "ossm/state/machine.h"
#include "restart_rest_logic.h"
#include "services/communication/remote_request.h"

namespace fake {

// What the guards ask.
bool homed = false;
bool resting = false;       // after a restart that nobody asked for
bool onOwnButton = false;   // the event comes from the OSSM's own button
bool faultCurrent = true;
bool hasHat = true;
bool preflightSafe = true;
Menu option = Menu::SimplePenetration;

// What the actions did.
int homings = 0;
int stops = 0;
int restarts = 0;
std::string page;

void reset() {
    homed = resting = onOwnButton = false;
    faultCurrent = hasHat = preflightSafe = true;
    option = Menu::SimplePenetration;
    homings = stops = restarts = 0;
    page.clear();
    online = false;
}

}  // namespace fake

BLEState bleState;

// ---- guards
bool ossmIsStrokeTooShort() { return false; }
bool ossmIsNotHomed() { return !fake::homed; }
bool ossmIsPreflightSafe() { return fake::preflightSafe; }
Menu ossmGetMenuOption() { return fake::option; }
bool ossmMotorSafetyEventCurrent(const MotorSafetyFault &) { return fake::faultCurrent; }
bool ossmPressedOnDevice() { return fake::onOwnButton; }
bool ossmHomingStartupFailed() { return false; }
bool ossmHomingTicketCurrent(homing_session::Ticket) { return true; }
bool ossmHasForceLimit() { return fake::hasHat; }
bool ossmRestsAfterRestart() { return fake::resting; }

// ---- actions that count here
void ossmStartHoming() {
    ++fake::homings;
    fake::homed = false;
}
void ossmSetHomed(const HomingPassDone &) {
    fake::homed = true;
    fake::resting = false;
}
void ossmSetNotHomed() { fake::homed = false; }
void ossmEmergencyStop() { ++fake::stops; }
void ossmRestart() { ++fake::restarts; }
void ossmDrawHoming() {
    fake::page = "homing";
}
void ossmDrawMenu() { fake::page = "menu"; }
void ossmDrawRestarted() { fake::page = "restarted"; }

// ---- the rest
void ossmDrawHello() {}
void ossmStartSecondHoming(const HomingPassDone &) {}
void ossmSetHomingError(const HomingFailed &) {}
void ossmDrawPlayControls() {}
void ossmStartStreaming() {}
void ossmDrawPatternControls() {}
void ossmDrawPreflight() {}
void ossmResetSettingsStrokeEngine() {}
void ossmResetSettingsSimplePen() {}
void ossmArmWarmUp() {}
void ossmResetSettingsStreaming() {}
void ossmIncrementControlStrokeEngine() {}
void ossmIncrementControlStreaming() {}
void ossmStartSimplePenetration() {}
void ossmStartStrokeEngine() {}
void ossmDrawHelp() {}
void ossmDrawWiFi() {}
void ossmDrawUpdate() {}
void ossmDrawNoUpdate() {}
void ossmDrawUpdating() {}
void ossmDrawUpdateFailed() {}
void ossmStartUpdate() {}
void ossmStartInstall() {}
void ossmDrawUpdateAvailable() {}
void ossmDrawError() {}
void ossmCheckPairing() {}
void ossmDrawPairingSuccess() {}
void ossmDrawPairingFailed() {}
void ossmClearRemoteMenuAction() {}
void ossmSetNetworkError(const char *) {}
void ossmResetWiFi() {}
void ossmOpenBluetoothPairing() {}
void ossmCloseBluetoothPairing() {}
void ossmDrawBluetoothPairing() {}
void ossmDrawForgetBluetooth() {}
void ossmForgetBluetooth() {}
namespace menu {
void drawSavedPatterns() {}
bool confirmSavedPattern() { return true; }
}  // namespace menu
namespace streaming {
void storePatternInMenu(const SavePattern &) {}
void selectPatternInMenu(const SelectPattern &) {}
bool patternOwnerCurrent(const PatternReferenceLost &) { return true; }
}  // namespace streaming

namespace {

using Machine = sml::sm<OSSMStateMachine, sml::testing>;

std::string nameOf(const Machine &machine) {
    std::string name;
    machine.visit_current_states([&name](auto state) { name = state.c_str(); });
    return name;
}

bool homing(const std::string &state) { return state.rfind("homing", 0) == 0; }

// The start of the OSSM: it homes once and rests in its menu.
void boot(Machine &machine) {
    machine.process_event(Done{});
    TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
    machine.process_event(HomingPassDone{{}, 1});
    machine.process_event(HomingPassDone{{}, 2});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(1, fake::homings);
    TEST_ASSERT_TRUE(fake::homed);
}

// An event from the OSSM's own button; process_event() alone is one from
// outside.
template <typename Event>
void own(Machine &machine, Event event) {
    fake::onOwnButton = true;
    machine.process_event(event);
    fake::onOwnButton = false;
}

}  // namespace

void setUp() { fake::reset(); }
void tearDown() {}

// ---- after a restart that nobody asked for

void restartUnasked(Machine &machine) {
    fake::resting = true;
    machine.process_event(Done{});
}

void expectResting(const Machine &machine, const char *after) {
    TEST_ASSERT_EQUAL_STRING_MESSAGE("menu.restarted", nameOf(machine).c_str(), after);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, fake::homings, after);
}

void test_the_rod_rests_after_a_restart_that_nobody_asked_for() {
    Machine machine;
    restartUnasked(machine);
    expectResting(machine, "the start");
    TEST_ASSERT_EQUAL_STRING("restarted", fake::page.c_str());
}

// The released RADR connects again and asks for its mode, up to four times,
// and for the menu; an app has a home command and a virtual button.
void test_nothing_from_outside_ends_the_rest_after_a_restart() {
    Machine machine;
    restartUnasked(machine);
    for (int i = 0; i < 4; ++i) {
        machine.process_event(ReturnToMenu{});
        expectResting(machine, "a menu request");
        machine.process_event(Home{});
        expectResting(machine, "a home command");
        for (int option = 0; option < static_cast<int>(Menu::NUM_OPTIONS); ++option) {
            fake::option = static_cast<Menu>(option);
            machine.process_event(ButtonPress{});
            expectResting(machine, "a press from outside");
        }
        machine.process_event(DoublePress{});
        machine.process_event(LongPress{});
        machine.process_event(Done{});
        machine.process_event(Error{});
        machine.process_event(EmergencyStop{});
        expectResting(machine, "everything else from outside");
    }
    own(machine, LongPress{});
    expectResting(machine, "holding the own button");
    TEST_ASSERT_EQUAL_INT(0, fake::restarts);
}

void test_the_own_button_ends_the_rest_and_the_next_menu_is_the_menu() {
    Machine machine;
    restartUnasked(machine);
    own(machine, ButtonPress{});
    TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(1, fake::homings);
    machine.process_event(HomingPassDone{{}, 1});
    machine.process_event(HomingPassDone{{}, 2});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
    machine.process_event(Home{});
    TEST_ASSERT_EQUAL_INT(2, fake::homings);
}

// Somebody stops the homing that the press started. Behind the plain menu the
// remote's next request would start it again.
void test_a_stopped_homing_comes_back_to_the_rest() {
    for (const bool ownButton : {true, false}) {
        fake::reset();
        Machine machine;
        restartUnasked(machine);
        own(machine, ButtonPress{});
        if (ownButton) own(machine, LongPress{});
        else machine.process_event(EmergencyStop{});
        TEST_ASSERT_EQUAL_STRING("menu.restarted", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(1, fake::homings);
    }
}

void test_a_reviewed_motor_fault_comes_back_to_the_rest() {
    Machine machine;
    restartUnasked(machine);
    machine.process_event(MotorSafetyFault{1});
    TEST_ASSERT_EQUAL_STRING("error.idle", nameOf(machine).c_str());
    machine.process_event(MotorSafetyReviewed{});
    expectResting(machine, "a reviewed motor fault");
}

// The open mode is noted in flash when it starts and forgotten when the state
// says that it is over. Every state of the table, new ones included: no play
// mode and no homing may count as over.
int modesChecked = 0;

template <typename State>
struct StateOf {};

// The table's own entries without a name (the end of the machine).
template <typename State>
void checkModeIsOver(StateOf<State>) {}

template <char... Name>
void checkModeIsOver(StateOf<sml::aux::string<char, Name...>>) {
    const char name[] = {Name..., '\0'};
    const bool open = remote_request::isPlayMode(name) || remote_request::isHoming(name) ||
                      remote_request::isHomeFirstPage(name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(!open, restart_rest::modeIsOver(name), name);
    ++modesChecked;
}

template <typename... States>
void checkEachModeIsOver(sml::aux::type_list<States...>) {
    modesChecked = 0;
    (checkModeIsOver(StateOf<States>{}), ...);
    TEST_ASSERT_GREATER_THAN_INT(30, modesChecked);
}

void test_an_open_mode_is_forgotten_only_when_it_is_over() {
    checkEachModeIsOver(Machine::states{});
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("menu.idle"));
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("error.idle"));
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("coolDown.idle"));
    TEST_ASSERT_FALSE(restart_rest::modeIsOver("driveLab.idle"));
}

// Every state there is, new ones included: whatever ends a page (a menu
// request, which is also what a lost link sends, a held button, a stop) never
// starts a homing.
int statesTried = 0;

template <typename State, typename Event>
void endWith(Event end) {
    for (int flags = 0; flags < 4; ++flags) {
        fake::reset();
        fake::homed = flags & 1;
        fake::resting = flags & 2;
        Machine machine;
        machine.set_current_states(sml::state<State>);
        // Some states only pass on to the next one: a mode that isn't homed
        // goes to homing. The event comes once the machine rests.
        machine.process_event(sml::back::anonymous{});
        const std::string before = nameOf(machine);
        const int homings = fake::homings;
        machine.process_event(end);
        const std::string after = nameOf(machine);
        const std::string label = before + " -> " + after;
        TEST_ASSERT_EQUAL_INT_MESSAGE(homings, fake::homings, label.c_str());
        if (!homing(before)) TEST_ASSERT_FALSE_MESSAGE(homing(after), label.c_str());
    }
    ++statesTried;
}

template <typename Event, typename... States>
void endEach(Event end, sml::aux::type_list<States...>) {
    statesTried = 0;
    (endWith<States>(end), ...);
    // The table has far more; this only makes sure that the list isn't empty.
    TEST_ASSERT_GREATER_THAN_INT(30, statesTried);
}

void test_a_menu_request_starts_a_homing_from_no_state() {
    endEach(ReturnToMenu{}, Machine::states{});
}

void test_a_held_button_and_a_stop_start_a_homing_from_no_state() {
    endEach(LongPress{}, Machine::states{});
    endEach(EmergencyStop{}, Machine::states{});
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_rod_rests_after_a_restart_that_nobody_asked_for);
    RUN_TEST(test_nothing_from_outside_ends_the_rest_after_a_restart);
    RUN_TEST(test_the_own_button_ends_the_rest_and_the_next_menu_is_the_menu);
    RUN_TEST(test_a_stopped_homing_comes_back_to_the_rest);
    RUN_TEST(test_a_reviewed_motor_fault_comes_back_to_the_rest);
    RUN_TEST(test_an_open_mode_is_forgotten_only_when_it_is_over);
    RUN_TEST(test_a_menu_request_starts_a_homing_from_no_state);
    RUN_TEST(test_a_held_button_and_a_stop_start_a_homing_from_no_state);
    return UNITY_END();
}
