// The real state table (src/ossm/state/machine.h) with stand-ins for what its
// rows do. A homing is the only thing here that would move the carriage.

#include <unity.h>

#include <string>
#include <vector>

#include "ossm/state/machine.h"
#include "restart_rest_logic.h"
#include "services/communication/remote_request.h"
#include "wifi_window.h"

namespace fake {

// What the guards ask.
bool homed = false;
bool slipped = false;       // the belt, in a tension test, and no home since
bool resting = false;       // after a restart that nobody asked for
bool undone = false;        // the last update was sent back, and nobody was told
bool onOwnButton = false;   // the event comes from the OSSM's own button
bool faultCurrent = true;
bool leaving = false;       // a mode's task is on its way out
bool hasHat = true;
bool preflightSafe = true;
bool belowStrokeLimit = false;
bool slipSeenHoming = false;
bool testAfterHoming = false;
bool paired = false;        // to a dashboard account
bool shortlyOffline = false;  // off the network, but for less than a minute
Menu option = Menu::SimplePenetration;

// What the actions did.
int homings = 0;
int stops = 0;
int restarts = 0;
int testPresses = 0;
int updatesRead = 0;
bool rehomeNotice = false;
bool homingSaidWhy = false;  // the homing page named the slipped belt
std::string page;

void reset() {
    homed = slipped = resting = undone = onOwnButton = leaving = false;
    faultCurrent = hasHat = preflightSafe = true;
    belowStrokeLimit = slipSeenHoming = testAfterHoming = false;
    paired = shortlyOffline = false;
    option = Menu::SimplePenetration;
    homings = stops = restarts = testPresses = updatesRead = 0;
    rehomeNotice = homingSaidWhy = false;
    page.clear();
    online = false;
}

}  // namespace fake

BLEState bleState;

// ---- guards
bool ossmIsStrokeTooShort() { return fake::belowStrokeLimit; }
bool ossmIsNotHomed() { return !fake::homed; }
bool ossmIsPreflightSafe() { return fake::preflightSafe; }
Menu ossmGetMenuOption() { return fake::option; }
bool ossmMotorSafetyEventCurrent(const MotorSafetyFault &) { return fake::faultCurrent; }
bool ossmPressedOnDevice() { return fake::onOwnButton; }
bool ossmHomingStartupFailed() { return false; }
bool ossmHomingTicketCurrent(homing_session::Ticket) { return true; }
bool ossmHasForceLimit() { return fake::hasHat; }
bool ossmBeltSlipSeen() { return fake::slipSeenHoming; }
bool ossmBeltTensionAfterHoming() { return fake::testAfterHoming; }
bool ossmBeltTensionSlipped() { return fake::slipped; }
bool ossmRestsAfterRestart() { return fake::resting; }
bool ossmUpdateUndone() { return fake::undone; }
bool ossmPressureHoldLeaving() { return fake::leaving; }
bool ossmPressureHoldLeftCurrent(const PressureHoldLeft &) { return true; }
bool ossmTeachLeaving() { return fake::leaving; }
bool ossmTeachLeftCurrent(const TeachLeft &) { return true; }
bool ossmFindDepthLeaving() { return fake::leaving; }
bool ossmFindDepthLeftCurrent(const FindDepthLeft &) { return true; }
bool ossmWithoutHatOffered() { return false; }
bool ossmSetupNetworkLocked() {
    return !wifi_window::mayOpenSetup(fake::online || fake::shortlyOffline, fake::paired,
                                      fake::onOwnButton);
}

// ---- actions that count here
void ossmStartHoming() {
    ++fake::homings;
    fake::homed = false;
}
void ossmSetHomed(const HomingPassDone &) {
    fake::homed = true;
    fake::slipped = false;
    fake::resting = false;
}
void ossmSetNotHomed() { fake::homed = false; }
void ossmEmergencyStop() { ++fake::stops; }
void ossmRestart() { ++fake::restarts; }
void ossmRestartWithoutHat() { ++fake::restarts; }
void ossmSetBeltTensionAfterHoming(bool resume) { fake::testAfterHoming = resume; }
void ossmNoteRehomeAfterSlip() { fake::rehomeNotice = true; }
void ossmDrawHoming() {
    fake::page = "homing";
    fake::homingSaidWhy = fake::rehomeNotice;
    fake::rehomeNotice = false;
}
void ossmDrawMenu() { fake::page = "menu"; }
void ossmDrawBeltSlipped() { fake::page = "belt slipped"; }
void ossmDrawRestarted() { fake::page = "restarted"; }
void ossmShowUpdateUndone() {
    fake::page = "update undone";
    fake::undone = false;
}
void ossmReadUpdateFailed() { ++fake::updatesRead; }
void ossmStartBeltTension() {
    fake::page = "belt test";
    fake::slipped = false;
}

// ---- the rest
void ossmDrawHello() {}
void ossmStartSecondHoming(const HomingPassDone &) {}
void ossmSetHomingError(const HomingFailed &) {}
void ossmDismissLowSupply() {}
void ossmDrawPlayControls() {}
void ossmStartStreaming() {}
void ossmDrawPatternControls() {}
void ossmDrawPreflight() {}
void ossmResetSettingsStrokeEngine() {}
void ossmResetSettingsSimplePen() {}
void ossmArmWarmUp() {}
void ossmNoteModeHoming() {}
void ossmSelectBeltTension(bool) {}
void ossmClearBeltSlip() { fake::slipSeenHoming = false; }
void ossmDrawBeltSlipAlert() { fake::page = "belt slipping"; }
void ossmBeltTensionPress() { ++fake::testPresses; }
void ossmResetSettingsStreaming() {}
void ossmIncrementControlStrokeEngine() {}
void ossmIncrementControlStreaming() {}
void ossmStartSimplePenetration() {}
void ossmStartStrokeEngine() {}
void ossmDrawHelp() {}
void ossmDrawErrorHelp() {}
void ossmDrawWiFi() {}
void ossmDrawWiFiClosed() { fake::page = "setup closed"; }
void ossmDrawPairingWiFi() {}
void ossmDrawUpdateWiFi() {}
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
void ossmFailPairing() {}
bool ossmPairingWindowEnded(const PairingEnded &event, bool paired) { return event.paired == paired; }
void ossmFailPairingOffline() {}
void ossmClearRemoteMenuAction() {}
void ossmSetNetworkError(const char *) {}
void ossmResetWiFi() {}
void ossmDrawStiffness() {}
void ossmDrawHealth() {}
void ossmDrawCoolDown() {}
void ossmStartDriveLab() {}
void ossmDriveLabPress() {}
void ossmDriveLabBack() {}
void ossmResetSettingsPressureHold() {}
void ossmStartPressureHold() {}
void ossmPressureHoldPress() {}
void ossmPressureHoldRelease() {}
void ossmPressureHoldLeave(bool) {}
void ossmPressureHoldSlack() {}
void ossmStartTeach() {}
void ossmTeachPress() {}
void ossmTeachAgain() {}
void ossmTeachLeave(bool) {}
void ossmStartFindDepth() {}
void ossmFindDepthPress() {}
void ossmFindDepthForget() {}
void ossmFindDepthLeave() {}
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
namespace ramp_test {
bool offered() { return true; }
void drawChooser() {}
void choose() {}
void start() {}
void skipStep() {}
}  // namespace ramp_test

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

void openBeltTest(Machine &machine, bool withHat) {
    fake::option = withHat ? Menu::BeltTension : Menu::TensionTestSimple;
    own(machine, ButtonPress{});
    TEST_ASSERT_EQUAL_STRING("beltTension.idle", nameOf(machine).c_str());
}

// The belt slips in the test, then `leave` ends it.
template <typename Leave>
void slipAndLeave(Machine &machine, Leave leave) {
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    leave(machine);
}

void loseLink(Machine &machine) { machine.process_event(ReturnToMenu{}); }

void expectStillOnThePage(const Machine &machine, const char *after) {
    TEST_ASSERT_EQUAL_STRING_MESSAGE("menu.beltSlipped", nameOf(machine).c_str(), after);
    TEST_ASSERT_EQUAL_INT_MESSAGE(1, fake::homings, after);
    TEST_ASSERT_FALSE_MESSAGE(fake::homed, after);
}

}  // namespace

void setUp() { fake::reset(); }
void tearDown() {}

// A remote that falls asleep, or a phone that locks, while somebody turns the
// tension screw: the OSSM stops, says so, and stays still.
void test_a_lost_link_after_a_slip_starts_no_homing() {
    for (const bool withHat : {true, false}) {
        fake::reset();
        Machine machine;
        boot(machine);
        openBeltTest(machine, withHat);
        fake::slipped = true;
        machine.process_event(ReturnToMenu{});
        expectStillOnThePage(machine, "the lost link");
        TEST_ASSERT_EQUAL_INT(1, fake::stops);
        TEST_ASSERT_EQUAL_STRING("belt slipped", fake::page.c_str());
    }
}

void test_a_long_press_after_a_slip_starts_no_homing_either() {
    Machine machine;
    slipAndLeave(machine, [](Machine &open) { own(open, LongPress{}); });
    expectStillOnThePage(machine, "the long press");
    TEST_ASSERT_EQUAL_INT(1, fake::stops);
    TEST_ASSERT_EQUAL_STRING("belt slipped", fake::page.c_str());
}

// Only the OSSM's own button moves the rod in the test: a hand may be at the
// screw. An app's virtual button and a home command do nothing.
void test_nothing_from_outside_moves_the_rod_in_the_test() {
    for (const bool slipped : {false, true}) {
        fake::reset();
        Machine machine;
        boot(machine);
        openBeltTest(machine, true);
        fake::slipped = slipped;
        TEST_ASSERT_FALSE(machine.process_event(Home{}));
        TEST_ASSERT_FALSE(machine.process_event(ButtonPress{}));
        TEST_ASSERT_EQUAL_STRING("beltTension.idle", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(0, fake::testPresses);
        TEST_ASSERT_EQUAL_INT(1, fake::homings);
        own(machine, ButtonPress{});
        TEST_ASSERT_EQUAL_INT(1, fake::testPresses);
    }
}

// A remote that comes back asks for its mode again and for the menu again and
// again, an app opens a page or a mode with a press of its own, an app has a
// virtual button, and an app can send a home command.
void test_nothing_from_outside_leaves_the_page_after_a_slip() {
    Machine machine;
    slipAndLeave(machine, loseLink);
    for (int i = 0; i < 3; ++i) {
        machine.process_event(ReturnToMenu{});
        expectStillOnThePage(machine, "a menu request");
        machine.process_event(Home{});
        expectStillOnThePage(machine, "a home command");
        for (int option = 0; option < static_cast<int>(Menu::NUM_OPTIONS); ++option) {
            fake::option = static_cast<Menu>(option);
            machine.process_event(ButtonPress{});
            expectStillOnThePage(machine, "a press from outside");
        }
        machine.process_event(DoublePress{});
        expectStillOnThePage(machine, "a double press");
        machine.process_event(LongPress{});
        expectStillOnThePage(machine, "a long press from outside");
        machine.process_event(Done{});
        expectStillOnThePage(machine, "done");
        machine.process_event(Error{});
        expectStillOnThePage(machine, "error");
    }
    TEST_ASSERT_EQUAL_INT(0, fake::restarts);
}

// The menu behind the page would home for the next mode that a remote asks
// for, so holding the button doesn't lead there.
void test_holding_the_own_button_stays_on_that_page() {
    Machine machine;
    slipAndLeave(machine, loseLink);
    own(machine, LongPress{});
    expectStillOnThePage(machine, "holding the own button");
}

void test_the_own_button_homes_from_that_page_and_the_homing_says_why() {
    Machine machine;
    slipAndLeave(machine, loseLink);
    own(machine, ButtonPress{});
    TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(2, fake::homings);
    TEST_ASSERT_TRUE(fake::homingSaidWhy);
    machine.process_event(HomingPassDone{{}, 1});
    machine.process_event(HomingPassDone{{}, 2});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
    TEST_ASSERT_TRUE(fake::homed);
    // From here on the menu is the menu again.
    machine.process_event(EmergencyStop{});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
}

// Somebody stops the homing that the click started: the belt has still
// slipped, so the page comes back.
void test_a_stopped_homing_comes_back_to_that_page() {
    for (const bool ownButton : {true, false}) {
        fake::reset();
        Machine machine;
        slipAndLeave(machine, loseLink);
        own(machine, ButtonPress{});
        machine.process_event(HomingPassDone{{}, 1});
        if (ownButton) own(machine, LongPress{});
        else machine.process_event(EmergencyStop{});
        TEST_ASSERT_EQUAL_STRING("menu.beltSlipped", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(2, fake::homings);
        TEST_ASSERT_FALSE(fake::homed);
    }
}

// A stop, the servo's alarm and a hot motor end the test as well. Each of
// their pages leads back to the page after a slip, not past it.
void test_every_way_out_of_the_test_leads_to_that_page() {
    {
        Machine machine;
        slipAndLeave(machine, [](Machine &open) { open.process_event(EmergencyStop{}); });
        expectStillOnThePage(machine, "an emergency stop in the test");
    }
    fake::reset();
    {
        Machine machine;
        slipAndLeave(machine, [](Machine &open) { open.process_event(ThermalStop{}); });
        TEST_ASSERT_EQUAL_STRING("coolDown.idle", nameOf(machine).c_str());
        machine.process_event(ReturnToMenu{});
        expectStillOnThePage(machine, "the cool-down page");
    }
    fake::reset();
    {
        Machine machine;
        slipAndLeave(machine, [](Machine &open) { open.process_event(MotorSafetyFault{1}); });
        TEST_ASSERT_EQUAL_STRING("error.idle", nameOf(machine).c_str());
        machine.process_event(MotorSafetyReviewed{});
        expectStillOnThePage(machine, "a reviewed motor fault");
    }
}

void test_a_stop_and_a_motor_fault_work_on_that_page() {
    Machine machine;
    slipAndLeave(machine, loseLink);
    TEST_ASSERT_TRUE(machine.process_event(EmergencyStop{}));
    expectStillOnThePage(machine, "an emergency stop");
    TEST_ASSERT_EQUAL_INT(2, fake::stops);
    machine.process_event(MotorSafetyFault{1});
    TEST_ASSERT_EQUAL_STRING("error.idle", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(1, fake::homings);
}

// Without a slip the home still describes the carriage's place.
void test_leaving_a_test_without_a_slip_keeps_the_home() {
    for (const bool lostLink : {true, false}) {
        fake::reset();
        Machine machine;
        boot(machine);
        openBeltTest(machine, true);
        if (lostLink) machine.process_event(ReturnToMenu{});
        else own(machine, LongPress{});
        TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(1, fake::homings);
        TEST_ASSERT_TRUE(fake::homed);
    }
}

// Where a press on `option` in the menu leads. `asked`: a menu request of a
// remote or an app, not only its virtual button.
std::string pressIn(Menu option, bool ownButton, bool asked = false) {
    Machine machine;
    fake::homings = 0;
    boot(machine);
    fake::option = option;
    bleState.remoteMenuAction = asked;
    if (ownButton) own(machine, ButtonPress{});
    else machine.process_event(ButtonPress{});
    bleState.remoteMenuAction = false;
    return nameOf(machine);
}

// The setup network has no password: a press from outside opens it only while
// the OSSM still needs it. The OSSM's own button always does.
void test_a_press_from_outside_opens_no_setup_network_on_an_ossm_in_use() {
    for (int flags = 0; flags < 4; ++flags) {
        fake::reset();
        fake::online = flags & 1;
        fake::paired = flags & 2;
        const bool inUse = fake::online && fake::paired;
        TEST_ASSERT_EQUAL_STRING(inUse ? "menu.idle" : "wifi.idle",
                                 pressIn(Menu::WiFiSetup, false).c_str());
        TEST_ASSERT_EQUAL_STRING("wifi.idle", pressIn(Menu::WiFiSetup, true).c_str());
    }
}

// A paired OSSM is off its network for some seconds after every start.
void test_a_short_break_opens_no_setup_network_from_outside() {
    const auto press = [](Menu option, bool ownButton) {
        fake::reset();
        fake::paired = fake::shortlyOffline = true;
        return pressIn(option, ownButton);
    };
    TEST_ASSERT_EQUAL_STRING("menu.idle", press(Menu::WiFiSetup, false).c_str());
    TEST_ASSERT_EQUAL_STRING("update.failed", press(Menu::UpdateOSSM, false).c_str());
    TEST_ASSERT_EQUAL_STRING("pairing.failed", press(Menu::Pairing, false).c_str());
    TEST_ASSERT_EQUAL_STRING("wifi.idle", press(Menu::WiFiSetup, true).c_str());
    TEST_ASSERT_EQUAL_STRING("update.wifi.idle", press(Menu::UpdateOSSM, true).c_str());
    TEST_ASSERT_EQUAL_STRING("pairing.wifi.idle", press(Menu::Pairing, true).c_str());
}

// Without Wi-Fi a menu request for the update or the pairing says so. It opens
// no setup network, on a new OSSM either.
void test_a_menu_request_without_wifi_fails_instead() {
    TEST_ASSERT_EQUAL_STRING("update.failed", pressIn(Menu::UpdateOSSM, false, true).c_str());
    fake::reset();
    TEST_ASSERT_EQUAL_STRING("pairing.failed", pressIn(Menu::Pairing, false, true).c_str());
}

// The setup network closed by itself: every page that had opened it says so,
// and one press leads back to the menu.
void test_a_setup_network_that_closed_by_itself_says_so() {
    for (const Menu option : {Menu::WiFiSetup, Menu::UpdateOSSM, Menu::Pairing}) {
        fake::reset();
        Machine machine;
        boot(machine);
        fake::option = option;
        own(machine, ButtonPress{});
        machine.process_event(WifiSetupClosed{});
        TEST_ASSERT_EQUAL_STRING("wifi.closed", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_STRING("setup closed", fake::page.c_str());
        own(machine, ButtonPress{});
        TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(1, fake::homings);
    }
}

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
                      remote_request::waitsForOwnButton(name);
    TEST_ASSERT_EQUAL_INT_MESSAGE(!open, restart_rest::modeIsOver(name), name);
    ++modesChecked;
}

template <typename... States>
void checkEachModeIsOver(sml::aux::type_list<States...>) {
    modesChecked = 0;
    (checkModeIsOver(StateOf<States>{}), ...);
    TEST_ASSERT_GREATER_THAN_INT(60, modesChecked);
}

void test_an_open_mode_is_forgotten_only_when_it_is_over() {
    checkEachModeIsOver(Machine::states{});
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("menu.idle"));
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("error.idle"));
    TEST_ASSERT_TRUE(restart_rest::modeIsOver("coolDown.idle"));
    TEST_ASSERT_FALSE(restart_rest::modeIsOver("driveLab.idle"));
}

// An update that was sent back is told when the menu comes for the first time.
// A remote's request leaves that page like any other, and the next menu is the
// menu.
void test_an_update_that_was_undone_is_told_once() {
    for (const bool ownButton : {true, false}) {
        fake::reset();
        Machine machine;
        fake::undone = true;
        machine.process_event(Done{});
        TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
        machine.process_event(HomingPassDone{{}, 1});
        machine.process_event(HomingPassDone{{}, 2});
        TEST_ASSERT_EQUAL_STRING("update.failed", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_STRING("update undone", fake::page.c_str());
        TEST_ASSERT_TRUE(fake::homed);
        if (ownButton) own(machine, ButtonPress{});
        else machine.process_event(ReturnToMenu{});
        TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
        TEST_ASSERT_EQUAL_INT(ownButton ? 1 : 0, fake::updatesRead);
        TEST_ASSERT_EQUAL_INT(1, fake::homings);
    }
}

// The page about the rod comes first: its press homes.
void test_the_rest_comes_before_the_news() {
    Machine machine;
    fake::undone = true;
    restartUnasked(machine);
    expectResting(machine, "the start");
    own(machine, ButtonPress{});
    machine.process_event(HomingPassDone{{}, 1});
    machine.process_event(HomingPassDone{{}, 2});
    TEST_ASSERT_EQUAL_STRING("update undone", fake::page.c_str());
}

// Every state there is, new ones included: whatever ends a page (a menu
// request, which is also what a lost link sends, a held button, a stop) never
// starts a homing.
int statesTried = 0;

template <typename State, typename Event>
void endWith(Event end) {
    for (int flags = 0; flags < 128; ++flags) {
        fake::reset();
        fake::homed = flags & 1;
        fake::slipped = flags & 2;
        fake::leaving = flags & 4;
        fake::slipSeenHoming = flags & 8;
        fake::testAfterHoming = flags & 16;
        fake::resting = flags & 32;
        fake::undone = flags & 64;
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
    TEST_ASSERT_GREATER_THAN_INT(60, statesTried);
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
    RUN_TEST(test_a_lost_link_after_a_slip_starts_no_homing);
    RUN_TEST(test_a_long_press_after_a_slip_starts_no_homing_either);
    RUN_TEST(test_nothing_from_outside_moves_the_rod_in_the_test);
    RUN_TEST(test_nothing_from_outside_leaves_the_page_after_a_slip);
    RUN_TEST(test_holding_the_own_button_stays_on_that_page);
    RUN_TEST(test_the_own_button_homes_from_that_page_and_the_homing_says_why);
    RUN_TEST(test_a_stopped_homing_comes_back_to_that_page);
    RUN_TEST(test_every_way_out_of_the_test_leads_to_that_page);
    RUN_TEST(test_a_stop_and_a_motor_fault_work_on_that_page);
    RUN_TEST(test_leaving_a_test_without_a_slip_keeps_the_home);
    RUN_TEST(test_a_press_from_outside_opens_no_setup_network_on_an_ossm_in_use);
    RUN_TEST(test_a_short_break_opens_no_setup_network_from_outside);
    RUN_TEST(test_a_menu_request_without_wifi_fails_instead);
    RUN_TEST(test_a_setup_network_that_closed_by_itself_says_so);
    RUN_TEST(test_the_rod_rests_after_a_restart_that_nobody_asked_for);
    RUN_TEST(test_nothing_from_outside_ends_the_rest_after_a_restart);
    RUN_TEST(test_the_own_button_ends_the_rest_and_the_next_menu_is_the_menu);
    RUN_TEST(test_a_stopped_homing_comes_back_to_the_rest);
    RUN_TEST(test_a_reviewed_motor_fault_comes_back_to_the_rest);
    RUN_TEST(test_an_open_mode_is_forgotten_only_when_it_is_over);
    RUN_TEST(test_an_update_that_was_undone_is_told_once);
    RUN_TEST(test_the_rest_comes_before_the_news);
    RUN_TEST(test_a_menu_request_starts_a_homing_from_no_state);
    RUN_TEST(test_a_held_button_and_a_stop_start_a_homing_from_no_state);
    return UNITY_END();
}
