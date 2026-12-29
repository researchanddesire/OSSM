#ifndef OSSM_STATE_MACHINE_H
#define OSSM_STATE_MACHINE_H

#include "ossm/streaming/drawn_pattern.h"
#include "boost/sml.hpp"

#include "ossm/menu/menu.h"
#include "actions.h"
#include "guards.h"
#include "bluetooth.h"
#include "../Events.h"
#include "../streaming/saved_pattern.h"
#include "../../utils/update.h"
#include "../ramp_test/ramp_test.h"

namespace sml = boost::sml;

struct OSSMStateMachine {
    auto operator()() const {
        using namespace sml;
        using namespace actions;
        using namespace guards;
        // Tuning-test builds with an OSSM HAT (false everywhere else).
        auto rampTestOffered = [] { return ramp_test::offered(); };

        return make_transition_table(
        // clang-format off
            "idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "menu.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing.forward"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "homing.backward"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "simplePenetration.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "streaming.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "strokeEngine.pattern"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.failed"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.success.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pairing.wifi.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (stopWifiPortal, setNotHomed) = "error"_s,
            "update.wifi.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (stopWifiPortal, setNotHomed) = "error"_s,
            "update.checking"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.available"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.installing"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "update.failed"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "wifi.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (stopWifiPortal, setNotHomed) = "error"_s,
            "wifi.closed"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "help.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "blePairing.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (closeBluetoothPairing, setNotHomed) = "error"_s,
            "bleForget.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "rampTest.choose"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "rampTest.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "rampTest.running"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "rampTest.finished"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "beltTension.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "error.idle"_s + event<MotorSafetyReviewed> / setNotHomed = "menu"_s,
            "error.help"_s + event<MotorSafetyReviewed> / setNotHomed = "menu"_s,
#ifdef AJ_DEVELOPMENT_HARDWARE
            *"idle"_s + done = "menu"_s,
#else
            // After a restart that nobody asked for the rod stays where it is:
            // "menu" shows menu.restarted instead (see there).
            *"idle"_s + done[restsAfterRestart] = "menu"_s,
            "idle"_s + done / drawHello = "homing"_s,
#endif

            "homing"_s / (drawHoming, startHoming) = "homing.forward"_s,
            "homing.forward"_s [homingStartupFailed] / emergencyStop = "error"_s,
            "homing.forward"_s + error / emergencyStop = "error"_s,
            "homing.forward"_s + event<HomingFailed>[currentHomeFailure] / (setHomingError, emergencyStop) = "error"_s,
            // No ReturnToMenu here: a menu request (a remote, its link dropping)
            // never cancels homing. Only the stops below do.
            "homing.forward"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.forward"_s + buttonPress / dismissLowSupply,
            "homing.forward"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.forward"_s + event<HomingPassDone>[forwardHomeDone] / startSecondHoming = "homing.backward"_s,
            "homing.backward"_s [homingStartupFailed] / emergencyStop = "error"_s,
            "homing.backward"_s + error / emergencyStop = "error"_s,
            "homing.backward"_s + event<HomingFailed>[currentHomeFailure] / (setHomingError, emergencyStop) = "error"_s,
            "homing.backward"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.backward"_s + buttonPress / dismissLowSupply,
            "homing.backward"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone && (isStrokeTooShort)] / emergencyStop = "error"_s,
            // A pass stopped on a skipping belt: homed on the furthest the
            // command went; tell the user and take them to the tension test.
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone && beltSlipSeen] / (setHomed, drawBeltSlipAlert) = "beltSlipAlert"_s,
            // Homing that a tension test asked for goes on into that test.
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone && beltTensionAfterHoming] / (setHomed, clearBeltTensionAfterHoming) = "beltTension"_s,
            // Completion otherwise returns to a menu. A subsequent mode needs an
            // explicit request; stale completion cannot trigger automatic Home.
            // When a mode chosen on the OSSM's own button asked for this homing,
            // the menu says "Homing done" and names it (noteModeHoming): its
            // click is that request.
            "homing.backward"_s + event<HomingPassDone>[backwardHomeDone] / setHomed = "menu"_s,
            "beltSlipAlert"_s + event<MotorSafetyFault>[currentSafetyFault] / (clearBeltSlip, setNotHomed) = "error"_s,
            "beltSlipAlert"_s + buttonPress / (clearBeltSlip, selectTensionTestSimple) = "beltTension"_s,
            "beltSlipAlert"_s + longPress / clearBeltSlip = "menu"_s,
            "beltSlipAlert"_s + event<ReturnToMenu> / clearBeltSlip = "menu"_s,
            "beltSlipAlert"_s + emergencyStopEvent / (emergencyStop, clearBeltSlip) = "menu"_s,

            // After a slip in the belt tension test every way back to the menu
            // ends on a page of its own until a homing is done: a skipped
            // tooth moved the carriage against the motor's frame, and somebody
            // may still have a hand at the tension screw. The page says that
            // the rod moves next, and only the OSSM's own button starts it. A
            // remote can't, not even with a home command: the released RADR
            // asks for its mode again each time it connects, and the menu of
            // an unhomed OSSM would home for that. The page's name begins with
            // "menu" because a remote asks for the menu until the name does.
            "menu"_s [beltTensionSlipped] / (drawBeltSlipped, clearRemoteMenuAction, clearBeltTensionAfterHoming) = "menu.beltSlipped"_s,
            "menu.beltSlipped"_s + buttonPress[pressedOnDevice] / noteRehomeAfterSlip = "homing"_s,
            "menu.beltSlipped"_s + emergencyStopEvent / (emergencyStop, setNotHomed),
            "menu.beltSlipped"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            // The same after a restart that nobody asked for (a crash, a dip in
            // the supply, a power cut in a mode; services/restartRest.h): the
            // person may still be in place, and a home goes out to the deepest
            // point. Also after a crash of a version that is new on this OSSM
            // (services/newVersion.h), which may crash again and again. The
            // page stands in for the menu until a home is done.
            "menu"_s [restsAfterRestart] / (drawRestarted, clearRemoteMenuAction, clearBeltTensionAfterHoming) = "menu.restarted"_s,
            "menu.restarted"_s + buttonPress[pressedOnDevice] = "homing"_s,
            "menu.restarted"_s + emergencyStopEvent / (emergencyStop, setNotHomed),
            "menu.restarted"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "menu"_s [updateUndone] / (showUpdateUndone, clearRemoteMenuAction, clearBeltTensionAfterHoming) = "update.failed"_s,
            "menu"_s / (drawMenu, clearRemoteMenuAction, clearBeltTensionAfterHoming) = "menu.idle"_s,
            "savedPatterns.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "menu.idle"_s + event<streaming::SelectPattern> / [](const streaming::SelectPattern &request) { streaming::selectPatternInMenu(request); },
            "menu.idle"_s + buttonPress[isOption(Menu::SavedPatterns)] / [] { menu::drawSavedPatterns(); } = "savedPatterns.idle"_s,
            "savedPatterns.idle"_s + event<menu::WiredPatternChoice>[([] { return menu::confirmSavedPattern(); })] = "menu"_s,
            "savedPatterns.idle"_s + buttonPress = "menu"_s,
            "savedPatterns.idle"_s + longPress = "menu"_s,
            "savedPatterns.idle"_s + returnToMenu = "menu"_s,
            "savedPatterns.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "menu.idle"_s + event<streaming::SavePattern> / [](const streaming::SavePattern &request) { streaming::storePatternInMenu(request); },
            "menu.idle"_s + buttonPress[(isOption(Menu::SimplePenetration))] = "simplePenetration"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::StrokeEngine))] = "strokeEngine"_s,
            // Warm Up Mode is Stroke Engine with a force ceiling: same states.
            "menu.idle"_s + buttonPress[(isOption(Menu::WarmUp)) && hasForceLimit] / armWarmUp = "strokeEngine"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Streaming))] = "streaming"_s,
            // Tuning-test builds only (src/ossm/ramp_test, docs/ramp-test.md).
            "menu.idle"_s + buttonPress[(isOption(Menu::RampTest)) && rampTestOffered] = "rampTest"_s,
            // Belt tension test: wired remote only (no Bluetooth target).
            "menu.idle"_s + buttonPress[(isOption(Menu::BeltTension)) && hasForceLimit] / selectBeltTension = "beltTension"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::TensionTestSimple))] / selectTensionTestSimple = "beltTension"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && isOnline] = "pairing"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && !isOnline && needsWifi] / failPairingOffline = "pairing.failed"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Pairing)) && !isOnline] = "pairing.wifi"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::UpdateOSSM))] = "update"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::WiFiSetup)) && !setupLocked] = "wifi"_s,
            // Bluetooth pairing opens only from the OSSM's own button.
            "menu.idle"_s + buttonPress[isOption(Menu::BluetoothPairing) && pressedOnDevice] = "blePairing"_s,
            "menu.idle"_s + buttonPress[isOption(Menu::ForgetBluetooth) && pressedOnDevice] = "bleForget"_s,
            "menu.idle"_s + buttonPress[isOption(Menu::Help)] = "help"_s,
            "menu.idle"_s + buttonPress[(isOption(Menu::Restart))] = "restart"_s,
            "menu.idle"_s + home / setNotHomed = "homing"_s,

            "simplePenetration"_s [isNotHomed] / noteModeHoming = "homing"_s,
            "simplePenetration"_s [isPreflightSafe] / (resetSettingsSimplePen, drawPlayControls, startSimplePenetration) = "simplePenetration.idle"_s,
            "simplePenetration"_s / drawPreflight = "simplePenetration.preflight"_s,
            "simplePenetration.preflight"_s + done / (resetSettingsSimplePen, drawPlayControls, startSimplePenetration) = "simplePenetration.idle"_s,
            "simplePenetration.preflight"_s + longPress = "menu"_s,
            "simplePenetration.preflight"_s + returnToMenu = "menu"_s,
            "simplePenetration.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "simplePenetration.preflight"_s + home / setNotHomed = "homing"_s,
            "simplePenetration.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "simplePenetration.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "simplePenetration.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "simplePenetration.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            "strokeEngine"_s [isNotHomed] / noteModeHoming = "homing"_s,
            "strokeEngine"_s [isPreflightSafe] / (resetSettingsStrokeEngine, drawPlayControls, startStrokeEngine) = "strokeEngine.idle"_s,
            "strokeEngine"_s / drawPreflight = "strokeEngine.preflight"_s,
            "strokeEngine.preflight"_s + done / (resetSettingsStrokeEngine, drawPlayControls, startStrokeEngine) = "strokeEngine.idle"_s,
            "strokeEngine.preflight"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + buttonPress / incrementControlStrokeEngine = "strokeEngine.idle"_s,
            "strokeEngine.idle"_s + doublePress / drawPatternControls = "strokeEngine.pattern"_s,
            "strokeEngine.pattern"_s + buttonPress / drawPlayControls = "strokeEngine.idle"_s,
            "strokeEngine.pattern"_s + doublePress / drawPlayControls = "strokeEngine.idle"_s,
            "strokeEngine.pattern"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "strokeEngine.pattern"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "strokeEngine.preflight"_s + event<ReturnToMenu> = "menu"_s,
            "strokeEngine.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "strokeEngine.preflight"_s + home / setNotHomed = "homing"_s,
            "strokeEngine.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.pattern"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "strokeEngine.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "strokeEngine.pattern"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            // The drive guard (services/driveGuard.h, docs/drive-guard.md):
            // a servo alarm ends play on the error page with the alarm's
            // message and recovery step; a motor too hot ends it on the
            // cool-down page, which goes back to the menu once it cooled.
            "simplePenetration.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "strokeEngine.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "strokeEngine.pattern"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "streaming.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "simplePenetration.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "strokeEngine.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "strokeEngine.pattern"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "streaming.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "coolDown"_s / drawCoolDown = "coolDown.idle"_s,
            "coolDown.idle"_s + buttonPress = "menu"_s,
            "coolDown.idle"_s + doublePress = "menu"_s,
            "coolDown.idle"_s + longPress = "menu"_s,
            "coolDown.idle"_s + returnToMenu = "menu"_s,
            "coolDown.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "coolDown.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,

            "streaming"_s [isNotHomed] / noteModeHoming = "homing"_s,
            "streaming"_s [isPreflightSafe] / (resetSettingsStreaming, drawPlayControls, startStreaming) = "streaming.idle"_s,
            "streaming"_s / drawPreflight = "streaming.preflight"_s,
            "streaming.preflight"_s + done / (resetSettingsStreaming, drawPlayControls, startStreaming) = "streaming.idle"_s,
            "streaming.preflight"_s + longPress = "menu"_s,
            "streaming.idle"_s + event<streaming::PatternReferenceLost>[([](const streaming::PatternReferenceLost &event) { return streaming::patternOwnerCurrent(event); })] / emergencyStop = "menu"_s,
            "streaming.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "streaming.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "streaming.idle"_s + buttonPress / incrementControlStreaming = "streaming.idle"_s,
            "streaming.preflight"_s + returnToMenu = "menu"_s,
            "streaming.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "streaming.preflight"_s + home / setNotHomed = "homing"_s,
            "streaming.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "streaming.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,

            // Ramp Test: pick a program, pass the knob preflight, run. Stops
            // as Stroke Engine does; the run puts register 0x03 back itself.
            "rampTest"_s [isNotHomed] = "homing"_s,
            "rampTest"_s / [] { ramp_test::drawChooser(); } = "rampTest.choose"_s,
            "rampTest.choose"_s + buttonPress / [] { ramp_test::choose(); } = "rampTest.check"_s,
            "rampTest.choose"_s + longPress = "menu"_s,
            "rampTest.choose"_s + returnToMenu = "menu"_s,
            "rampTest.choose"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "rampTest.check"_s [isPreflightSafe] / [] { ramp_test::start(); } = "rampTest.running"_s,
            "rampTest.check"_s / drawPreflight = "rampTest.preflight"_s,
            "rampTest.preflight"_s + done / [] { ramp_test::start(); } = "rampTest.running"_s,
            "rampTest.preflight"_s + longPress = "menu"_s,
            "rampTest.preflight"_s + returnToMenu = "menu"_s,
            "rampTest.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "rampTest.preflight"_s + home / setNotHomed = "homing"_s,
            "rampTest.running"_s + buttonPress / [] { ramp_test::skipStep(); },
            "rampTest.running"_s + done = "rampTest.finished"_s,
            "rampTest.running"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "rampTest.running"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "rampTest.running"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "rampTest.running"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "rampTest.running"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "rampTest.running"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "rampTest.finished"_s + buttonPress = "menu"_s,
            "rampTest.finished"_s + longPress = "menu"_s,
            "rampTest.finished"_s + returnToMenu = "menu"_s,

            // Belt tension test (src/ossm/belt_tension, docs/belt-tension-test.md).
            // It needs a home and goes on by itself once a home it asked for is
            // done.
            "beltTension"_s [isNotHomed] / markBeltTensionAfterHoming = "homing"_s,
            "beltTension"_s / startBeltTension = "beltTension.idle"_s,
            // Only the OSSM's own button moves the rod here, and there is no
            // row for a home command: somebody has a hand at the tension screw.
            "beltTension.idle"_s + buttonPress[pressedOnDevice] / beltTensionPress,
            // Leaving keeps the home unless the belt slipped in this session.
            // After a slip "menu" shows its own page first (see there).
            "beltTension.idle"_s + longPress[beltTensionSlipped] / (emergencyStop, setNotHomed) = "menu"_s,
            "beltTension.idle"_s + longPress / emergencyStop = "menu"_s,
            "beltTension.idle"_s + event<ReturnToMenu>[beltTensionSlipped] / (emergencyStop, setNotHomed) = "menu"_s,
            "beltTension.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "beltTension.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "beltTension.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "beltTension.idle"_s + event<ThermalStop> / (emergencyStop, setNotHomed) = "coolDown"_s,

            // docs/pairing.md. Wi-Fi may be gone when a press asks for another
            // code: on the OSSM itself that leads to its Wi-Fi setup.
            "pairing"_s [isOnline] / checkPairing = "pairing.idle"_s,
            "pairing"_s / failPairingOffline = "pairing.failed"_s,
            "pairing.idle"_s + event<PairingEnded>[windowPaired] = "pairing.success"_s,
            "pairing.idle"_s + event<PairingEnded>[windowFailed] / failPairing = "pairing.failed"_s,
            "pairing.idle"_s + buttonPress = "menu"_s,
            "pairing.idle"_s + longPress = "menu"_s,
            "pairing.idle"_s + returnToMenu = "menu"_s,
            "pairing.failed"_s + buttonPress[!isOnline && pressedOnDevice] = "pairing.wifi"_s,
            "pairing.failed"_s + buttonPress = "pairing"_s,
            "pairing.failed"_s + longPress = "menu"_s,
            "pairing.failed"_s + returnToMenu = "menu"_s,

            "pairing.success"_s / drawPairingSuccess = "pairing.success.idle"_s,
            "pairing.success.idle"_s + buttonPress = "menu"_s,
            "pairing.success.idle"_s + longPress = "menu"_s,
            "pairing.success.idle"_s + returnToMenu = "menu"_s,

            "pairing.wifi"_s / drawPairingWiFi = "pairing.wifi.idle"_s,
            "pairing.wifi.idle"_s + done = "pairing"_s,
            "pairing.wifi.idle"_s + buttonPress = "menu"_s,
            "pairing.wifi.idle"_s + longPress = "menu"_s,
            "pairing.wifi.idle"_s + returnToMenu / stopWifiPortal = "menu"_s,
            "pairing.wifi.idle"_s + wifiSetupClosed / drawWiFiClosed = "wifi.closed"_s,
            "pairing.wifi.idle"_s + wifiJoinChanged / drawWiFiJoin,

            "update"_s [isOnline] / (drawUpdate, startUpdate) = "update.checking"_s,
            "update"_s [needsWifi] / (setNetworkError("wifi"), drawUpdateFailed) = "update.failed"_s,
            // No Wi-Fi: the setup page, then the check once the OSSM is online.
            "update"_s = "update.wifi"_s,
            "update.wifi"_s / drawUpdateWiFi = "update.wifi.idle"_s,
            "update.wifi.idle"_s + done = "update"_s,
            "update.wifi.idle"_s + buttonPress = "menu"_s,
            "update.wifi.idle"_s + longPress = "menu"_s,
            "update.wifi.idle"_s + returnToMenu / stopWifiPortal = "menu"_s,
            "update.wifi.idle"_s + wifiSetupClosed / drawWiFiClosed = "wifi.closed"_s,
            "update.wifi.idle"_s + wifiJoinChanged / drawWiFiJoin,
            "update.checking"_s + updateUnavailable / drawNoUpdate = "update.idle"_s,
            "update.checking"_s + updateAvailable / drawUpdateAvailable = "update.available"_s,
            "update.checking"_s + updateFailed / drawUpdateFailed = "update.failed"_s,
            "update.checking"_s + updateTaskEnded / startUpdate,
            "update.available"_s + buttonPress / (drawUpdating, startInstall) = "update.installing"_s,
            "update.available"_s + longPress = "menu"_s,
            "update.available"_s + returnToMenu = "menu"_s,
            "update.installing"_s + updateFailed / drawUpdateFailed = "update.failed"_s,
            "update.idle"_s + buttonPress = "menu"_s,
            "update.idle"_s + returnToMenu = "menu"_s,
            "update.failed"_s + buttonPress / readUpdateFailed = "menu"_s,
            "update.failed"_s + returnToMenu = "menu"_s,

            "wifi"_s / drawWiFi = "wifi.idle"_s,
            "wifi.idle"_s + done / stopWifiPortal = "menu"_s,
            "wifi.idle"_s + buttonPress / stopWifiPortal = "menu"_s,
            // Forgets the network, so only the OSSM's own button does it.
            "wifi.idle"_s + longPress[pressedOnDevice] / resetWiFi = "restart"_s,
            "wifi.idle"_s + returnToMenu / stopWifiPortal = "menu"_s,
            "wifi.idle"_s + wifiSetupClosed / drawWiFiClosed = "wifi.closed"_s,
            "wifi.idle"_s + wifiJoinChanged / drawWiFiJoin,
            "wifi.closed"_s + buttonPress = "menu"_s,
            "wifi.closed"_s + longPress = "menu"_s,
            "wifi.closed"_s + returnToMenu = "menu"_s,

            "blePairing"_s / (openBluetoothPairing, drawBluetoothPairing) = "blePairing.idle"_s,
            "blePairing.idle"_s + buttonPress / closeBluetoothPairing = "menu"_s,
            "blePairing.idle"_s + longPress / closeBluetoothPairing = "menu"_s,
            "blePairing.idle"_s + returnToMenu / closeBluetoothPairing = "menu"_s,

            "bleForget"_s / drawForgetBluetooth = "bleForget.idle"_s,
            "bleForget.idle"_s + longPress[pressedOnDevice] / forgetBluetooth,
            "bleForget.idle"_s + buttonPress = "menu"_s,
            "bleForget.idle"_s + returnToMenu = "menu"_s,

#ifdef OSSM_DRIVE_LAB
            // Drive Tuning Lab: bench tests of the servo's loop settings,
            // run from the wired remote. Every way out goes through the menu,
            // the error page or homing, which put the drive's own values back.
            "menu.idle"_s + buttonPress[isOption(Menu::DriveLab) && hasForceLimit] = "driveLab"_s,
            "driveLab"_s [isNotHomed] = "homing"_s,
            "driveLab"_s / startDriveLab = "driveLab.idle"_s,
            "driveLab.idle"_s + buttonPress / driveLabPress = "driveLab.idle"_s,
            "driveLab.idle"_s + doublePress / driveLabBack = "driveLab.idle"_s,
            "driveLab.idle"_s + longPress / (emergencyStop, setNotHomed) = "menu"_s,
            "driveLab.idle"_s + event<ReturnToMenu> / emergencyStop = "menu"_s,
            "driveLab.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "driveLab.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "driveLab.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (emergencyStop, setNotHomed) = "error"_s,
#endif

            // Stiffness: a setting page (turn to set, press to go back). It
            // writes nothing to the drive; play applies it.
            "menu.idle"_s + buttonPress[isOption(Menu::Stiffness) && hasForceLimit] = "stiffness"_s,
            // The page holds the carriage so each setting can be felt: home first.
            "stiffness"_s [isNotHomed] = "homing"_s,
            "stiffness"_s / drawStiffness = "stiffness.idle"_s,
            "stiffness.idle"_s + buttonPress / emergencyStop = "menu"_s,
            "stiffness.idle"_s + doublePress / emergencyStop = "menu"_s,
            "stiffness.idle"_s + longPress / emergencyStop = "menu"_s,
            "stiffness.idle"_s + returnToMenu / emergencyStop = "menu"_s,
            "stiffness.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "stiffness.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "stiffness.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (emergencyStop, setNotHomed) = "error"_s,

            // Constant-pressure hold and grind (src/ossm/pressure_hold,
            // docs/pressure-hold.md). The speed knob is the pressure, so the
            // knob must be at zero to start, as in every play mode. A long
            // press or a menu request asks the mode's task to retract first;
            // it posts PressureHoldLeft when done, and a second long press
            // while it retracts stops at once. Every way out drops the cap to
            // the least (emergencyStop -> pressure_hold::slack).
            "menu.idle"_s + buttonPress[isOption(Menu::PressureHold) && hasForceLimit] = "pressureHold"_s,
            "pressureHold"_s [isNotHomed] = "homing"_s,
            "pressureHold"_s [isPreflightSafe] / (resetSettingsPressureHold, startPressureHold) = "pressureHold.idle"_s,
            "pressureHold"_s / drawPreflight = "pressureHold.preflight"_s,
            "pressureHold.preflight"_s + done / (resetSettingsPressureHold, startPressureHold) = "pressureHold.idle"_s,
            "pressureHold.preflight"_s + longPress = "menu"_s,
            "pressureHold.preflight"_s + returnToMenu = "menu"_s,
            "pressureHold.preflight"_s + emergencyStopEvent / setNotHomed = "menu"_s,
            "pressureHold.preflight"_s + home / setNotHomed = "homing"_s,
            "pressureHold.preflight"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,
            "pressureHold.idle"_s + buttonPress / pressureHoldPress,
            "pressureHold.idle"_s + doublePress / pressureHoldRelease,
            "pressureHold.idle"_s + longPress[pressureHoldLeaving] / (emergencyStop, setNotHomed) = "menu"_s,
            "pressureHold.idle"_s + longPress / pressureHoldLeaveUnhomed,
            "pressureHold.idle"_s + event<ReturnToMenu>[pressureHoldLeaving] / emergencyStop = "menu"_s,
            "pressureHold.idle"_s + event<ReturnToMenu> / pressureHoldLeave,
            "pressureHold.idle"_s + event<PressureHoldLeft>[pressureHoldLeftCurrent && pressureHoldLeftUnhomes] / (emergencyStop, setNotHomed) = "menu"_s,
            "pressureHold.idle"_s + event<PressureHoldLeft>[pressureHoldLeftCurrent] / emergencyStop = "menu"_s,
            "pressureHold.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "pressureHold.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "pressureHold.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "pressureHold.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "pressureHold.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (emergencyStop, setNotHomed) = "error"_s,

            // Teach by hand (src/ossm/teach, docs/teach-by-hand.md). The
            // knob is not used, so there is no preflight; a saved stroke plays
            // from Streaming, which has its own. A long press or a menu
            // request asks the mode's task to stop recording and put the
            // drive's own 0x01 and gains back; it posts TeachLeft when done
            // (unhome when the carriage moved against home), and a second
            // long press while it does stops at once. Every way out leaves
            // the cap at its least and restores the drive (emergencyStop).
            "menu.idle"_s + buttonPress[isOption(Menu::Teach) && hasForceLimit] = "teach"_s,
            "teach"_s [isNotHomed] = "homing"_s,
            "teach"_s / startTeach = "teach.idle"_s,
            "teach.idle"_s + buttonPress / teachPress,
            "teach.idle"_s + doublePress / teachAgain,
            "teach.idle"_s + longPress[teachLeaving] / (emergencyStop, setNotHomed) = "menu"_s,
            "teach.idle"_s + longPress / teachLeaveUnhomed,
            "teach.idle"_s + event<ReturnToMenu>[teachLeaving] / emergencyStop = "menu"_s,
            "teach.idle"_s + event<ReturnToMenu> / teachLeave,
            "teach.idle"_s + event<TeachLeft>[teachLeftCurrent && teachLeftUnhomes] / (emergencyStop, setNotHomed) = "menu"_s,
            "teach.idle"_s + event<TeachLeft>[teachLeftCurrent] / emergencyStop = "menu"_s,
            "teach.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "teach.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "teach.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "teach.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "teach.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (emergencyStop, setNotHomed) = "error"_s,

            // Find Depth (src/ossm/find_depth, docs/auto-depth.md). The knob
            // is not used: a press touches (slow approach at Warm Up Mode's
            // cap, stop on contact, retract at once), so there is no
            // preflight. A long press or a menu request asks the task to
            // retract if the carriage is out; it posts FindDepthLeft when
            // done, and a second long press while it does stops at once.
            // Every way out drops the cap to the least (emergencyStop).
            "menu.idle"_s + buttonPress[isOption(Menu::FindDepth) && hasForceLimit] = "findDepth"_s,
            "findDepth"_s [isNotHomed] = "homing"_s,
            "findDepth"_s / startFindDepth = "findDepth.idle"_s,
            "findDepth.idle"_s + buttonPress / findDepthPress,
            "findDepth.idle"_s + doublePress / findDepthForget,
            "findDepth.idle"_s + longPress[findDepthLeaving] / emergencyStop = "menu"_s,
            "findDepth.idle"_s + longPress / findDepthLeave,
            "findDepth.idle"_s + event<ReturnToMenu>[findDepthLeaving] / emergencyStop = "menu"_s,
            "findDepth.idle"_s + event<ReturnToMenu> / findDepthLeave,
            "findDepth.idle"_s + event<FindDepthLeft>[findDepthLeftCurrent] / emergencyStop = "menu"_s,
            "findDepth.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "findDepth.idle"_s + home / (emergencyStop, setNotHomed) = "homing"_s,
            "findDepth.idle"_s + event<DriveAlarm> / (emergencyStop, setNotHomed) = "error"_s,
            "findDepth.idle"_s + event<ThermalStop> / emergencyStop = "coolDown"_s,
            "findDepth.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / (emergencyStop, setNotHomed) = "error"_s,

            // Motor Health: temperature, supply and alarms (a readout; press
            // to go back). It writes nothing.
            "menu.idle"_s + buttonPress[isOption(Menu::MotorHealth) && hasForceLimit] = "health"_s,
            "health"_s / drawHealth = "health.idle"_s,
            "health.idle"_s + buttonPress = "menu"_s,
            "health.idle"_s + doublePress = "menu"_s,
            "health.idle"_s + longPress = "menu"_s,
            "health.idle"_s + returnToMenu = "menu"_s,
            "health.idle"_s + emergencyStopEvent / (emergencyStop, setNotHomed) = "menu"_s,
            "health.idle"_s + event<MotorSafetyFault>[currentSafetyFault] / setNotHomed = "error"_s,

            "help"_s / drawHelp = "help.idle"_s,
            "help.idle"_s + buttonPress = "menu"_s,
            "help.idle"_s + returnToMenu = "menu"_s,

            "error"_s / drawError = "error.idle"_s,
            // The servo stopped answering and the page offers to go on
            // without its readings.
            "error.idle"_s + buttonPress[withoutHatOffered] / restartWithoutHat = X,
            "error.idle"_s + buttonPress / drawErrorHelp = "error.help"_s,
            "error.help"_s + buttonPress / restart = X,

            "restart"_s / restart = X);

        // clang-format on
    }
};

#endif  // OSSM_STATE_MACHINE_H
