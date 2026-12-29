#ifndef OSSM_STATE_ACTIONS_H
#define OSSM_STATE_ACTIONS_H

#include "ossm/Events.h"

// Forward declarations for action implementations (defined in actions.cpp)
void ossmDrawHello();
void ossmDrawHoming();
void ossmDrawMenu();
void ossmStartHoming();
void ossmStartSecondHoming(const HomingPassDone &event);
void ossmSetHomingError(const HomingFailed &event);
void ossmDismissLowSupply();
bool ossmHomingStartupFailed();
bool ossmHomingTicketCurrent(homing_session::Ticket ticket);
void ossmDrawPlayControls();
void ossmStartStreaming();
void ossmDrawPatternControls();
void ossmDrawPreflight();
void ossmResetSettingsStrokeEngine();
void ossmResetSettingsSimplePen();
void ossmArmWarmUp();
void ossmNoteModeHoming();
bool ossmHasForceLimit();
void ossmStartBeltTension();
void ossmSelectBeltTension(bool simpleTest);
bool ossmBeltSlipSeen();
void ossmClearBeltSlip();
void ossmDrawBeltSlipAlert();
void ossmBeltTensionPress();
void ossmSetBeltTensionAfterHoming(bool resume);
bool ossmBeltTensionAfterHoming();
bool ossmBeltTensionSlipped();
void ossmDrawBeltSlipped();
void ossmNoteRehomeAfterSlip();
bool ossmRestsAfterRestart();
void ossmDrawRestarted();
bool ossmUpdateUndone();
void ossmShowUpdateUndone();
void ossmReadUpdateFailed();
void ossmResetSettingsStreaming();
void ossmIncrementControlStrokeEngine();
void ossmIncrementControlStreaming();
void ossmStartSimplePenetration();
void ossmStartStrokeEngine();
void ossmEmergencyStop();
void ossmDrawHelp();
void ossmDrawErrorHelp();
void ossmDrawWiFi();
void ossmDrawPairingWiFi();
void ossmDrawUpdateWiFi();
void ossmDrawWiFiClosed();
void ossmDrawWiFiJoin();
void ossmDrawUpdate();
void ossmDrawNoUpdate();
void ossmDrawUpdating();
void ossmDrawUpdateFailed();
void ossmStartUpdate();
void ossmStartInstall();
void ossmDrawUpdateAvailable();
void ossmDrawError();
void ossmSetHomed(const HomingPassDone &event);
void ossmSetNotHomed();
void ossmCheckPairing();
void ossmDrawPairingSuccess();
void ossmFailPairing();
void ossmFailPairingOffline();
void ossmClearRemoteMenuAction();
void ossmSetNetworkError(const char *code);
void ossmResetWiFi();
void ossmRestart();
void ossmDrawStiffness();
void ossmDrawHealth();
void ossmDrawCoolDown();
void ossmStartDriveLab();
void ossmDriveLabPress();
void ossmDriveLabBack();
void ossmResetSettingsPressureHold();
void ossmStartPressureHold();
void ossmPressureHoldPress();
void ossmPressureHoldRelease();
void ossmPressureHoldLeave(bool unhome);
void ossmPressureHoldSlack();
bool ossmPressureHoldLeaving();
bool ossmPressureHoldLeftCurrent(const PressureHoldLeft &event);
void ossmStartTeach();
void ossmTeachPress();
void ossmTeachAgain();
void ossmTeachLeave(bool unhome);
bool ossmTeachLeaving();
bool ossmTeachLeftCurrent(const TeachLeft &event);
void ossmStartFindDepth();
void ossmFindDepthPress();
void ossmFindDepthForget();
void ossmFindDepthLeave();
bool ossmFindDepthLeaving();
bool ossmFindDepthLeftCurrent(const FindDepthLeft &event);
bool ossmWithoutHatOffered();
void ossmRestartWithoutHat();

namespace actions {

    constexpr auto drawHello = []() { ossmDrawHello(); };
    // Every homing run after boot shows its own page: without it the menu or
    // play screen stayed up, looking frozen, while the machine homed.
    constexpr auto drawHoming = []() { ossmDrawHoming(); };
    constexpr auto dismissLowSupply = []() { ossmDismissLowSupply(); };

    constexpr auto drawMenu = []() { ossmDrawMenu(); };

    constexpr auto startHoming = []() { ossmStartHoming(); };
    constexpr auto homingStartupFailed = [] { return ossmHomingStartupFailed(); };
    constexpr auto startSecondHoming = [](const HomingPassDone &event) { ossmStartSecondHoming(event); };
    constexpr auto forwardHomeDone = [](const HomingPassDone &event) { return event.pass == 1 && ossmHomingTicketCurrent(event.ticket); };
    constexpr auto backwardHomeDone = [](const HomingPassDone &event) { return event.pass == 2 && ossmHomingTicketCurrent(event.ticket); };
    constexpr auto setHomingError = [](const HomingFailed &event) { ossmSetHomingError(event); };
    constexpr auto currentHomeFailure = [](const HomingFailed &event) { return ossmHomingTicketCurrent(event.ticket); };

    // Warm Up Mode: Stroke Engine entered with a force ceiling (OSSM HAT).
    constexpr auto armWarmUp = []() { ossmArmWarmUp(); };
    // A mode request that has to home first: the menu after homing names the
    // mode when it was chosen on the OSSM's own button (#3456).
    constexpr auto noteModeHoming = []() { ossmNoteModeHoming(); };
    constexpr auto hasForceLimit = []() { return ossmHasForceLimit(); };

    // Belt tension test (src/ossm/belt_tension).
    constexpr auto startBeltTension = []() { ossmStartBeltTension(); };
    constexpr auto beltTensionPress = []() { ossmBeltTensionPress(); };
    constexpr auto selectBeltTension = []() { ossmSelectBeltTension(false); };
    constexpr auto selectTensionTestSimple = []() { ossmSelectBeltTension(true); };
    // Homing stopped on a skipping belt (homing::beltSlipSeen).
    constexpr auto beltSlipSeen = [](const HomingPassDone &) { return ossmBeltSlipSeen(); };
    constexpr auto clearBeltSlip = []() { ossmClearBeltSlip(); };
    constexpr auto drawBeltSlipAlert = []() { ossmDrawBeltSlipAlert(); };
    // A tension test that had to home first goes on into the test.
    constexpr auto markBeltTensionAfterHoming = []() { ossmSetBeltTensionAfterHoming(true); };
    constexpr auto clearBeltTensionAfterHoming = []() { ossmSetBeltTensionAfterHoming(false); };
    constexpr auto beltTensionAfterHoming = [](const HomingPassDone &) { return ossmBeltTensionAfterHoming(); };
    // The belt slipped in a tension test and no homing has been done since: a
    // page takes the menu's place until the OSSM's own button is clicked.
    constexpr auto beltTensionSlipped = []() { return ossmBeltTensionSlipped(); };
    constexpr auto drawBeltSlipped = []() { ossmDrawBeltSlipped(); };
    constexpr auto noteRehomeAfterSlip = []() { ossmNoteRehomeAfterSlip(); };
    // Nobody asked for the last restart, and no home has been done since.
    constexpr auto restsAfterRestart = []() { return ossmRestsAfterRestart(); };
    constexpr auto drawRestarted = []() { ossmDrawRestarted(); };
    // The last update was sent back, and this start has not said so yet.
    constexpr auto updateUndone = []() { return ossmUpdateUndone(); };
    constexpr auto showUpdateUndone = []() { ossmShowUpdateUndone(); };
    constexpr auto readUpdateFailed = []() { ossmReadUpdateFailed(); };

    constexpr auto drawPlayControls = []() { ossmDrawPlayControls(); };

    constexpr auto startStreaming = []() { ossmStartStreaming(); };

    constexpr auto drawPatternControls = []() { ossmDrawPatternControls(); };

    constexpr auto drawPreflight = []() { ossmDrawPreflight(); };

    constexpr auto resetSettingsStrokeEngine = []() { ossmResetSettingsStrokeEngine(); };

    constexpr auto resetSettingsSimplePen = []() { ossmResetSettingsSimplePen(); };

    constexpr auto resetSettingsStreaming = []() { ossmResetSettingsStreaming(); };

    constexpr auto incrementControlStrokeEngine = []() { ossmIncrementControlStrokeEngine(); };

    constexpr auto incrementControlStreaming = []() { ossmIncrementControlStreaming(); };

    constexpr auto startSimplePenetration = []() { ossmStartSimplePenetration(); };

    constexpr auto startStrokeEngine = []() { ossmStartStrokeEngine(); };

    constexpr auto emergencyStop = []() { ossmEmergencyStop(); };

    constexpr auto drawHelp = []() { ossmDrawHelp(); };
    constexpr auto drawErrorHelp = []() { ossmDrawErrorHelp(); };

    constexpr auto drawWiFi = []() { ossmDrawWiFi(); };
    // Pairing and Update with no Wi-Fi: the setup page under their own title.
    constexpr auto drawPairingWiFi = []() { ossmDrawPairingWiFi(); };
    constexpr auto drawUpdateWiFi = []() { ossmDrawUpdateWiFi(); };
    constexpr auto drawWiFiClosed = []() { ossmDrawWiFiClosed(); };
    constexpr auto drawWiFiJoin = []() { ossmDrawWiFiJoin(); };

    constexpr auto drawUpdate = []() { ossmDrawUpdate(); };

    constexpr auto drawNoUpdate = []() { ossmDrawNoUpdate(); };

    constexpr auto drawUpdating = []() { ossmDrawUpdating(); };

    constexpr auto drawUpdateFailed = []() { ossmDrawUpdateFailed(); };

    // Spawns the OTA update task (TLS check + download run there, not on the
    // button task, which lacks the stack for a TLS handshake).
    constexpr auto startUpdate = []() { ossmStartUpdate(); };

    // Installs the update the last check offered (confirmed by button/BLE).
    constexpr auto startInstall = []() { ossmStartInstall(); };

    constexpr auto drawUpdateAvailable = []() { ossmDrawUpdateAvailable(); };

    constexpr auto stopWifiPortal = []() {};

    constexpr auto resetWiFi = []() { ossmResetWiFi(); };

    constexpr auto drawError = []() { ossmDrawError(); };

    constexpr auto checkPairing = []() { ossmCheckPairing(); };

    constexpr auto drawPairingSuccess = []() { ossmDrawPairingSuccess(); };

    // Why the pairing window ended without an owner: on the screen and over
    // Bluetooth. Offline is the same page when there was no Wi-Fi to try with.
    constexpr auto failPairing = []() { ossmFailPairing(); };
    constexpr auto failPairingOffline = []() { ossmFailPairingOffline(); };

    // A BLE-triggered menu action is finished once we are back in the menu.
    constexpr auto clearRemoteMenuAction = []() { ossmClearRemoteMenuAction(); };

    // Records why a network page failed (shown on screen and over BLE).
    constexpr auto setNetworkError = [](const char *code) {
        return [code]() { ossmSetNetworkError(code); };
    };

    constexpr auto setHomed = [](const HomingPassDone &event) { ossmSetHomed(event); };

    constexpr auto setNotHomed = []() { ossmSetNotHomed(); };

    constexpr auto restart = []() { ossmRestart(); };
    constexpr auto restartWithoutHat = []() { ossmRestartWithoutHat(); };
    constexpr auto withoutHatOffered = []() { return ossmWithoutHatOffered(); };

    // Drive Tuning Lab (OSSM_DRIVE_LAB builds): the bench tests of the
    // servo's loop settings (src/ossm/drive_lab/drive_lab.h).
    // Stiffness setting page (src/ossm/pages/stiffness.h).
    constexpr auto drawStiffness = []() { ossmDrawStiffness(); };

    // Motor Health page and the cool-down page (src/ossm/pages/health.h).
    constexpr auto drawHealth = []() { ossmDrawHealth(); };
    constexpr auto drawCoolDown = []() { ossmDrawCoolDown(); };

    constexpr auto startDriveLab = []() { ossmStartDriveLab(); };
    constexpr auto driveLabPress = []() { ossmDriveLabPress(); };
    constexpr auto driveLabBack = []() { ossmDriveLabBack(); };

    // Constant-pressure hold and grind (src/ossm/pressure_hold).
    constexpr auto resetSettingsPressureHold = []() { ossmResetSettingsPressureHold(); };
    constexpr auto startPressureHold = []() { ossmStartPressureHold(); };
    constexpr auto pressureHoldPress = []() { ossmPressureHoldPress(); };
    constexpr auto pressureHoldRelease = []() { ossmPressureHoldRelease(); };
    // A long press or a menu request: the task retracts, then posts
    // PressureHoldLeft. A second long press while it does stops at once.
    constexpr auto pressureHoldLeave = []() { ossmPressureHoldLeave(false); };
    constexpr auto pressureHoldLeaveUnhomed = []() { ossmPressureHoldLeave(true); };
    constexpr auto pressureHoldSlack = []() { ossmPressureHoldSlack(); };
    constexpr auto pressureHoldLeaving = []() { return ossmPressureHoldLeaving(); };
    constexpr auto pressureHoldLeftCurrent = [](const PressureHoldLeft &event) { return ossmPressureHoldLeftCurrent(event); };
    constexpr auto pressureHoldLeftUnhomes = [](const PressureHoldLeft &event) { return event.unhome; };

    // Teach by hand (src/ossm/teach).
    constexpr auto startTeach = []() { ossmStartTeach(); };
    constexpr auto teachPress = []() { ossmTeachPress(); };
    constexpr auto teachAgain = []() { ossmTeachAgain(); };
    // A long press or a menu request: the task stops recording, restores the
    // drive, then posts TeachLeft. A second long press while it does stops
    // at once.
    constexpr auto teachLeave = []() { ossmTeachLeave(false); };
    constexpr auto teachLeaveUnhomed = []() { ossmTeachLeave(true); };
    constexpr auto teachLeaving = []() { return ossmTeachLeaving(); };
    constexpr auto teachLeftCurrent = [](const TeachLeft &event) { return ossmTeachLeftCurrent(event); };
    constexpr auto teachLeftUnhomes = [](const TeachLeft &event) { return event.unhome; };

    // Find Depth (src/ossm/find_depth).
    constexpr auto startFindDepth = []() { ossmStartFindDepth(); };
    constexpr auto findDepthPress = []() { ossmFindDepthPress(); };
    constexpr auto findDepthForget = []() { ossmFindDepthForget(); };
    constexpr auto findDepthLeave = []() { ossmFindDepthLeave(); };
    constexpr auto findDepthLeaving = []() { return ossmFindDepthLeaving(); };
    constexpr auto findDepthLeftCurrent = [](const FindDepthLeft &event) { return ossmFindDepthLeftCurrent(event); };

}  // namespace actions

#endif  // OSSM_STATE_ACTIONS_H
