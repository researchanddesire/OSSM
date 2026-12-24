// The real state table (src/ossm/state/machine.h) with stand-ins for what its
// rows do. A homing is the only thing here that would move the carriage.

#include <unity.h>

#include <string>
#include <vector>

#include "ossm/state/machine.h"

namespace fake {

// What the guards ask.
bool homed = false;
bool slipped = false;       // the belt, in the tension test that is open
bool onOwnButton = false;   // the event comes from the OSSM's own button
bool faultCurrent = true;
bool leaving = false;       // a mode's task is on its way out
bool hasHat = true;
bool preflightSafe = true;
bool belowStrokeLimit = false;
bool slipSeenHoming = false;
bool testAfterHoming = false;
Menu option = Menu::SimplePenetration;

// What the actions did.
int homings = 0;
int stops = 0;
int restarts = 0;
bool rehomeNotice = false;
bool homingSaidWhy = false;  // the homing page named the slipped belt
std::string page;

void reset() {
    homed = slipped = onOwnButton = leaving = false;
    faultCurrent = hasHat = preflightSafe = true;
    belowStrokeLimit = slipSeenHoming = testAfterHoming = false;
    option = Menu::SimplePenetration;
    homings = stops = restarts = 0;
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
bool ossmPressureHoldLeaving() { return fake::leaving; }
bool ossmPressureHoldLeftCurrent(const PressureHoldLeft &) { return true; }
bool ossmTeachLeaving() { return fake::leaving; }
bool ossmTeachLeftCurrent(const TeachLeft &) { return true; }
bool ossmFindDepthLeaving() { return fake::leaving; }
bool ossmFindDepthLeftCurrent(const FindDepthLeft &) { return true; }
bool ossmWithoutHatOffered() { return false; }

// ---- actions that count here
void ossmStartHoming() {
    ++fake::homings;
    fake::homed = false;
}
void ossmSetHomed(const HomingPassDone &) { fake::homed = true; }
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
void ossmBeltTensionPress() {}
void ossmResetSettingsStreaming() {}
void ossmIncrementControlStrokeEngine() {}
void ossmIncrementControlStreaming() {}
void ossmStartSimplePenetration() {}
void ossmStartStrokeEngine() {}
void ossmDrawHelp() {}
void ossmDrawErrorHelp() {}
void ossmDrawWiFi() {}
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
void ossmDrawPairingFailed() {}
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

// A press of the OSSM's own button, and one that comes from outside.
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
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    own(machine, LongPress{});
    expectStillOnThePage(machine, "the long press");
    TEST_ASSERT_EQUAL_INT(1, fake::stops);
    TEST_ASSERT_EQUAL_STRING("belt slipped", fake::page.c_str());
}

// A remote asks for the menu again and again, an app opens a page or a mode
// with a press of its own, and an app has a virtual button.
void test_nothing_from_outside_leaves_the_page_after_a_slip() {
    Machine machine;
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    machine.process_event(ReturnToMenu{});
    for (int i = 0; i < 3; ++i) {
        machine.process_event(ReturnToMenu{});
        expectStillOnThePage(machine, "a menu request");
        for (const Menu option : {Menu::StrokeEngine, Menu::Streaming, Menu::UpdateOSSM, Menu::Restart}) {
            fake::option = option;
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

void test_the_own_button_homes_from_that_page_and_the_homing_says_why() {
    Machine machine;
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    machine.process_event(ReturnToMenu{});
    own(machine, ButtonPress{});
    TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(2, fake::homings);
    TEST_ASSERT_TRUE(fake::homingSaidWhy);
    machine.process_event(HomingPassDone{{}, 1});
    machine.process_event(HomingPassDone{{}, 2});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
    TEST_ASSERT_TRUE(fake::homed);
}

void test_a_home_command_homes_from_that_page() {
    Machine machine;
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    machine.process_event(ReturnToMenu{});
    machine.process_event(Home{});
    TEST_ASSERT_EQUAL_STRING("homing.forward", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(2, fake::homings);
    TEST_ASSERT_TRUE(fake::homingSaidWhy);
}

void test_holding_the_own_button_leaves_that_page_without_a_homing() {
    Machine machine;
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    machine.process_event(ReturnToMenu{});
    own(machine, LongPress{});
    TEST_ASSERT_EQUAL_STRING("menu.idle", nameOf(machine).c_str());
    TEST_ASSERT_EQUAL_INT(1, fake::homings);
    TEST_ASSERT_FALSE(fake::homed);
}

void test_a_stop_and_a_motor_fault_work_on_that_page() {
    Machine machine;
    boot(machine);
    openBeltTest(machine, true);
    fake::slipped = true;
    machine.process_event(ReturnToMenu{});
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

// Every state there is, new ones included: a menu request, which is also what
// a lost link sends, never starts a homing.
int statesTried = 0;

template <typename State>
void menuRequestIn() {
    for (int flags = 0; flags < 32; ++flags) {
        fake::reset();
        fake::homed = flags & 1;
        fake::slipped = flags & 2;
        fake::leaving = flags & 4;
        fake::slipSeenHoming = flags & 8;
        fake::testAfterHoming = flags & 16;
        Machine machine;
        machine.set_current_states(sml::state<State>);
        // Some states only pass on to the next one: a mode that isn't homed
        // goes to homing. The request comes once the machine rests.
        machine.process_event(sml::back::anonymous{});
        const std::string before = nameOf(machine);
        const int homings = fake::homings;
        machine.process_event(ReturnToMenu{});
        const std::string after = nameOf(machine);
        const std::string label = before + " -> " + after;
        TEST_ASSERT_EQUAL_INT_MESSAGE(homings, fake::homings, label.c_str());
        if (!homing(before)) TEST_ASSERT_FALSE_MESSAGE(homing(after), label.c_str());
    }
    ++statesTried;
}

template <typename... States>
void menuRequestInEach(sml::aux::type_list<States...>) {
    (menuRequestIn<States>(), ...);
}

void test_a_menu_request_starts_a_homing_from_no_state() {
    statesTried = 0;
    menuRequestInEach(Machine::states{});
    // The table has far more; this only makes sure that the list isn't empty.
    TEST_ASSERT_GREATER_THAN_INT(60, statesTried);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_lost_link_after_a_slip_starts_no_homing);
    RUN_TEST(test_a_long_press_after_a_slip_starts_no_homing_either);
    RUN_TEST(test_nothing_from_outside_leaves_the_page_after_a_slip);
    RUN_TEST(test_the_own_button_homes_from_that_page_and_the_homing_says_why);
    RUN_TEST(test_a_home_command_homes_from_that_page);
    RUN_TEST(test_holding_the_own_button_leaves_that_page_without_a_homing);
    RUN_TEST(test_a_stop_and_a_motor_fault_work_on_that_page);
    RUN_TEST(test_leaving_a_test_without_a_slip_keeps_the_home);
    RUN_TEST(test_a_menu_request_starts_a_homing_from_no_state);
    return UNITY_END();
}
