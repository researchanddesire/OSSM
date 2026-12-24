#include "OSSM.h"

#include <cmath>
#include <mutex>

#include "FirmwareProvenance.h"

#include "command/commands.hpp"
#include "ossm/pages/pairing.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/network.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/state_json.hpp"
#include "force_limit_logic.h"
#include "guard_logic.h"
#include "hat_features.h"
#include "services/board.h"
#include "services/forceLimit.h"
#include "services/stiffness.h"
#include "services/driveGuard.h"
#include "services/communication/mqtt.h"
#include "services/communication/queue.h"
#include "services/communication/rad_ble.h"
#include "services/communication/remote_request.h"
#include "services/motor.h"
#include "services/stepper.h"

namespace sml = boost::sml;
using namespace sml;

// Global OSSM pointer (kept for backward compatibility during migration)
OSSM *ossm = nullptr;

// Static member definition - now forwards to global settings
SettingPercents OSSM::setting = {.speed = 0,
                                 .stroke = 50,
                                 .sensation = 50,
                                 .depth = 10,
                                 .buffer = 100,
                                 .pattern = StrokePatterns::SimpleStroke};

// One remote press at a time: the choice is held for exactly that press.
static std::mutex pressLock;

OSSM::OSSM() {
    // Initialize global state from OSSM::setting
    settings = OSSM::setting;
    // A std::mutex takes its memory on the first lock. Taken at the first
    // remote press, it sat in the largest free block of internal RAM.
    std::lock_guard<std::mutex> firstLock(pressLock);
}

bool pressMenuEntryForRemote(Menu option) {
    if (stateMachine == nullptr) return false;
    std::lock_guard<std::mutex> lock(pressLock);
    menuState.currentOption = option;  // what the menu highlights
    menuState.remotePick.set(static_cast<int>(option));
    const bool taken = stateMachine->process_event(ButtonPress{});
    menuState.remotePick.clear();
    // The pages that follow (preflight) name the mode from currentOption.
    if (taken) menuState.currentOption = option;
    return taken;
}

bool OSSM::triggerMenuActionFromBle(Menu option) {
    if (stateMachine == nullptr) return false;
    String stateName;
    writeStateName(stateName);
    const bool isRestart = option == Menu::Restart;
    // Leaving the current page would cancel a homing run, and on the error
    // page the presses that leave it restart the processor.
    if (!remote_request::menuActionAllowed(stateName.c_str(), isRestart)) {
        ESP_LOGW("OSSM", "BLE menu action %d refused in %s", (int)option,
                 stateName.c_str());
        return false;
    }
    bleState.remoteMenuAction = true;
    // Restart is the one request that may end a homing run. A menu request
    // cannot, so stop the run the way a long press does.
    if (isRestart && remote_request::restartStopsHoming(stateName.c_str())) {
        stateMachine->process_event(EmergencyStop{});
    }
    // A second go:update while an update is offered is the install confirmation.
    if (option == Menu::UpdateOSSM && stateMachine->is("update.available"_s)) {
        stateMachine->process_event(ButtonPress{});
        return true;
    }
    // Leave whatever we are doing: play modes honour ReturnToMenu, the simple
    // info/result pages (update.idle, pairing.failed, help...) exit on a
    // button press.
    if (!stateMachine->is("menu.idle"_s)) {
        stateMachine->process_event(ReturnToMenu{});
    }
    // On the error page a press opens help, or goes on without the servo's
    // readings (pages::withoutHatOffered), and after a belt slip only the
    // OSSM's own button leaves the page. A requested restart is neither.
    if (isRestart && (stateMachine->is("error.idle"_s) || stateMachine->is("error.help"_s) ||
                      stateMachine->is("menu.beltSlipped"_s))) {
        ossmRestart();
        return true;
    }
    if (!stateMachine->is("menu.idle"_s)) {
        stateMachine->process_event(ButtonPress{});
    }
    if (!stateMachine->is("menu.idle"_s)) {
        ESP_LOGW("OSSM", "BLE menu action %d refused: not in a menu", (int)option);
        bleState.remoteMenuAction = false;
        return false;
    }
    pressMenuEntryForRemote(option);
    return true;
}

pairing_session::OpenAction OSSM::requestPairing() {
    using pairing_session::OpenAction;
    if (stateMachine == nullptr) return OpenAction::RefuseBusy;
    String stateName;
    writeStateName(stateName);
    const OpenAction action = pairing_session::decideOpen(
        remote_request::pairingPlace(stateName.c_str(), bluetoothUpdateRunning()),
        pages::pairingPhase());
    if (action == OpenAction::RefuseBusy) {
        ESP_LOGW("OSSM", "Pairing request refused in %s", stateName.c_str());
    }
    if (action != OpenAction::Open) return action;
    // Not out of the menu: a mode that somebody has started there since must
    // go on.
    if (stateName != "menu.idle") stateMachine->process_event(ReturnToMenu{});
    if (!stateMachine->is("menu.idle"_s)) return OpenAction::RefuseBusy;
    // Set in the menu, not before: entering it clears the flag.
    bleState.remoteMenuAction = true;
    return pressMenuEntryForRemote(Menu::Pairing) ? OpenAction::Open : OpenAction::RefuseBusy;
}

// A remote's mode request is a press on that mode's menu entry, so it is only
// made from the menu (remote_request::modeRequest). During homing it is
// dropped: homing ends in the menu and the remote asks again.
static void requestModeFromBle(Menu option, const String &stateName) {
    if (stateMachine == nullptr) return;
    // Too hot to play (docs/drive-guard.md): the cool-down page stays up
    // instead of a mode that the guard would stop again at once.
    if (driveGuard::hot()) {
        ESP_LOGW("OSSM", "BLE mode request %d refused: motor cooling down",
                 (int)option);
        Serial.printf("RAD_DRIVE_GUARD_REFUSED mode=%d\n", (int)option);
        return;
    }
    const auto request = remote_request::modeRequest(stateName.c_str());
    // Info pages (help, pairing, Wi-Fi, an offered update) go back to the menu.
    if (request == remote_request::ModeRequest::LeaveThenPress)
        stateMachine->process_event(ReturnToMenu{});
    if (request == remote_request::ModeRequest::Ignore ||
        !stateMachine->is("menu.idle"_s)) {
        ESP_LOGW("OSSM", "BLE mode request %d ignored in %s", (int)option,
                 stateName.c_str());
        return;
    }
    // The flag is up only for this press: the preflight guard and the mode's
    // reset both run inside it. A mode that has to home first is entered
    // after this call has returned, so it still waits for the knob.
    bleState.startingUnderBluetoothSpeed =
        guard_logic::startsUnderBluetoothSpeed(true, USE_SPEED_KNOB_AS_LIMIT);
    pressMenuEntryForRemote(option);
    bleState.startingUnderBluetoothSpeed = false;
}

void OSSM::ble_click(String commandString) {
    CommandValue command = commandFromString(commandString);
    ESP_LOGD("OSSM", "COMMAND: %d", command.command);

    String currentState;
    writeStateName(currentState);

    switch (command.command) {
        case Commands::goToStrokeEngine:
            requestModeFromBle(Menu::StrokeEngine, currentState);
            break;
        case Commands::goToSimplePenetration:
            requestModeFromBle(Menu::SimplePenetration, currentState);
            break;
        case Commands::goToStreaming:
            requestModeFromBle(Menu::Streaming, currentState);
            break;
        case Commands::goToWarmUp:
            // Without an OSSM HAT there is no force to limit: ignore it
            // instead of starting an unlimited Stroke Engine.
            if (forceLimit::available()) requestModeFromBle(Menu::WarmUp, currentState);
            break;
        case Commands::goToPressureHold:
            // Needs an OSSM HAT; the mode itself refuses a bus it cannot
            // write (src/ossm/pressure_hold).
            if (forceLimit::available()) requestModeFromBle(Menu::PressureHold, currentState);
            break;
        case Commands::goToTeach:
            // Needs an OSSM HAT; the mode itself refuses a bus it cannot
            // write (src/ossm/teach).
            if (forceLimit::available()) requestModeFromBle(Menu::Teach, currentState);
            break;
        case Commands::goToMenu:
            if (stateMachine == nullptr) break;
            // Homing ends in the menu by itself. A menu request, or the
            // remote's link dropping (nimble.cpp sends go:menu for it), must
            // not cancel it: that left the machine unhomed and the remote's
            // next mode request homed it again.
            if (remote_request::menuRequest(currentState.c_str()) ==
                remote_request::MenuRequest::AfterHoming) {
                ESP_LOGW("OSSM", "Menu request during %s: homing continues",
                         currentState.c_str());
                break;
            }
            stateMachine->process_event(ReturnToMenu{});
            break;
        case Commands::goToRestart:
            triggerMenuActionFromBle(Menu::Restart);
            break;
        case Commands::goToUpdate:
            triggerMenuActionFromBle(Menu::UpdateOSSM);
            break;
        case Commands::goToPairing:
            requestPairing();
            break;
        case Commands::setSpeed:
            writeBleSpeed(command.value, true);
            break;
        case Commands::setStroke:
            play_controls::setRemoteControl(PlayControls::STROKE, command.value);
            break;
        case Commands::setDepth:
            play_controls::setRemoteControl(PlayControls::DEPTH, command.value);
            break;
        case Commands::setSensation:
            play_controls::setRemoteControl(PlayControls::SENSATION, command.value);
            break;
        case Commands::setBuffer:
            play_controls::setRemoteControl(PlayControls::BUFFER, command.value);
            break;
        case Commands::setForce:
            play_controls::setRemoteForce(command.value);
            break;
        case Commands::setStiffness:
            stiffness::setPercent(command.value);
            break;
        case Commands::setPattern:
            settings.pattern = static_cast<StrokePatterns>(command.value % 7);
            break;
        case Commands::streamPosition:
            // Position (0-100)
            targetQueue.push({static_cast<uint8_t>(command.value),
                              static_cast<uint16_t>(command.time),
                              std::chrono::steady_clock::now()},
                             true);
            break;
        case Commands::setWifi:
        case Commands::ignore:
            break;
    }
}

void OSSM::writeStateName(String &output) {
    output.remove(0);
    if (stateMachine != nullptr) {
        stateMachine->visit_current_states(
            [&output](auto state) { output = state.c_str(); });
    }
}

bool OSSM::stateChanged(state_fingerprint::Watch<String> &watch) {
    const char *name = "";
    if (stateMachine != nullptr) {
        stateMachine->visit_current_states(
            [&name](auto state) { name = state.c_str(); });
    }
    return watch.changed({name,
                          {static_cast<int>(settings.speed), static_cast<int>(settings.stroke),
                           static_cast<int>(settings.sensation), static_cast<int>(settings.depth),
                           static_cast<int>(settings.pattern), static_cast<int>(settings.force),
                           forceLimit::available() ? 1 : 0, networkStatus.isPaired ? 1 : 0},
                          networkStatus.error,
                          pages::pairingCodeOnScreen(),
                          networkStatus.targetVersion,
                          sessionId});
}

// ┌──────────────────────────────────────────────────────────────────────┐
// │ MQTT TELEMETRY PAYLOAD — SHARED CONTRACT WITH RAD DASHBOARD        │
// │                                                                    │
// │ This payload is published via MQTT to `ossm/{macAddress}` and      │
// │ received by the Dashboard at:                                      │
// │   rad-app/src/app/api/lockbox/event/ossm/[mac]/route.ts            │
// │                                                                    │
// │ The Dashboard validates it with a Zod schema (payloadSchema).      │
// │ ANY change here MUST be mirrored in that Zod schema, and vice      │
// │ versa, or telemetry ingestion will silently fail (400 Bad Request). │
// │                                                                    │
// │ Required fields (all must be present):                             │
// │   timestamp  : number   — millis() uptime                         │
// │   state      : string   — Boost.SML state name                    │
// │   speed      : integer  — cast from float                         │
// │   stroke     : integer  — cast from float                         │
// │   sensation  : integer  — cast from float                         │
// │   depth      : integer  — cast from float                         │
// │   pattern    : integer  — StrokePatterns enum ordinal             │
// │   position   : number   — stepper position in mm (float)          │
// │   sessionId  : UUID     — regenerated each time a play mode starts  │
// │                                                                    │
// │ Optional fields:                                                   │
// │   meta       : string   — JSON-encoded metadata (optional)         │
// │                                                                    │
// │ This is also sent over BLE via NimBLE notifications.               │
// │ See: test/test_mqtt_payload/ for contract tests.                   │
// └──────────────────────────────────────────────────────────────────────┘
String OSSM::getCurrentState(bool includePairingCode) {
    StateJsonInput input;
    writeStateName(input.state);

    float positionMm = motor::getPositionMm();
    if (isnan(positionMm)) positionMm = 0.0f;

    const String provenanceId =
        firmware::provenance::currentTokenId().c_str();
    input.timestamp = (unsigned long)millis();
    input.speed = (int)settings.speed;
    input.stroke = (int)settings.stroke;
    input.sensation = (int)settings.sensation;
    input.depth = (int)settings.depth;
    input.buffer = (int)settings.buffer;
    input.pattern = static_cast<int>(settings.pattern);
    input.hat = forceLimit::available();
    input.force = force_limit::clampPercent(settings.force);
    if (hat_features::image.stiffness) input.stiffness = stiffness::percent();
    if (input.hat) {
        const auto health = driveGuard::status();
        if (health.available && std::isfinite(health.temperatureC))
            input.tempC = static_cast<int>(lroundf(health.temperatureC));
        input.guard = health.available ? drive_guard::noticeId(health.notice) : nullptr;
        input.alarm = health.available ? health.alarm : 0;
    }
    input.position = positionMm;
    input.sessionId = sessionId;
    input.error = networkStatus.error;
    input.pairingCode = pages::pairingCodeOnScreen();
    input.isPaired = networkStatus.isPaired;
    input.targetVersion = networkStatus.targetVersion;
    input.firmwareProvenanceId = provenanceId;
    return buildStateJson(input, includePairingCode);
}
