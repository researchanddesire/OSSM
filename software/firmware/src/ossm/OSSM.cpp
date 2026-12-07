#include "OSSM.h"

#include "FirmwareProvenance.h"

#include "command/commands.hpp"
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
#include "services/board.h"
#include "services/forceLimit.h"
#include "services/communication/mqtt.h"
#include "services/communication/queue.h"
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

OSSM::OSSM() {
    // Initialize global state from OSSM::setting
    settings = OSSM::setting;
}

bool OSSM::triggerMenuActionFromBle(Menu option) {
    if (stateMachine == nullptr) return false;
    bleState.remoteMenuAction = true;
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
    if (!stateMachine->is("menu.idle"_s)) {
        stateMachine->process_event(ButtonPress{});
    }
    if (!stateMachine->is("menu.idle"_s)) {
        ESP_LOGW("OSSM", "BLE menu action %d refused: not in a menu", (int)option);
        bleState.remoteMenuAction = false;
        return false;
    }
    menuState.currentOption = option;
    stateMachine->process_event(ButtonPress{});
    return true;
}

// The press that enters the play mode chosen in menuState. The flag is up
// only for this call: the preflight guard and the mode's reset both run
// inside it.
static void enterPlayModeOverBluetooth() {
    bleState.startingUnderBluetoothSpeed =
        guard_logic::startsUnderBluetoothSpeed(true, USE_SPEED_KNOB_AS_LIMIT);
    stateMachine->process_event(ButtonPress{});
    bleState.startingUnderBluetoothSpeed = false;
}

void OSSM::ble_click(String commandString) {
    CommandValue command = commandFromString(commandString);
    ESP_LOGD("OSSM", "COMMAND: %d", command.command);

    String currentState;
    writeStateName(currentState);

    switch (command.command) {
        case Commands::goToStrokeEngine:
            menuState.currentOption = Menu::StrokeEngine;
            if (stateMachine != nullptr) enterPlayModeOverBluetooth();
            break;
        case Commands::goToSimplePenetration:
            menuState.currentOption = Menu::SimplePenetration;
            if (stateMachine != nullptr) enterPlayModeOverBluetooth();
            break;
        case Commands::goToStreaming:
            menuState.currentOption = Menu::Streaming;
            if (stateMachine != nullptr) enterPlayModeOverBluetooth();
            break;
        case Commands::goToWarmUp:
            // Without an OSSM HAT there is no force to limit: ignore it
            // instead of starting an unlimited Stroke Engine.
            if (stateMachine != nullptr && forceLimit::available()) {
                menuState.currentOption = Menu::WarmUp;
                enterPlayModeOverBluetooth();
            }
            break;
        case Commands::goToMenu:
            if (stateMachine != nullptr) {
                stateMachine->process_event(ReturnToMenu{});
            }
            break;
        case Commands::goToRestart:
            triggerMenuActionFromBle(Menu::Restart);
            break;
        case Commands::goToUpdate:
            triggerMenuActionFromBle(Menu::UpdateOSSM);
            break;
        case Commands::goToPairing:
            triggerMenuActionFromBle(Menu::Pairing);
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

void OSSM::writeStateFingerprint(String &output) {
    // This buffer survives across BLE status polls. Appending each field in
    // place keeps an unchanged connected device off the shared heap.
    writeStateName(output);
    for (int value : {static_cast<int>(settings.speed), static_cast<int>(settings.stroke),
                      static_cast<int>(settings.sensation), static_cast<int>(settings.depth),
                      static_cast<int>(settings.pattern), static_cast<int>(settings.force),
                      forceLimit::available() ? 1 : 0}) {
        output += ':';
        output += value;
    }
    output += ':';
    output += networkStatus.error;
    output += ':';
    output += networkStatus.pairingCode;
    output += networkStatus.isPaired ? ":1:" : ":0:";
    output += networkStatus.targetVersion;
    output += ':';
    output += sessionId;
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
String OSSM::getCurrentState() {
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
    input.position = positionMm;
    input.sessionId = sessionId;
    input.error = networkStatus.error;
    input.pairingCode = networkStatus.pairingCode;
    input.isPaired = networkStatus.isPaired;
    input.targetVersion = networkStatus.targetVersion;
    input.firmwareProvenanceId = provenanceId;
    return buildStateJson(input);
}
