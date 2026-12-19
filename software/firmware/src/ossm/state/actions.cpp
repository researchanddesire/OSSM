#include "actions.h"

#include "ossm/belt_tension/belt_tension.h"
#include "ossm/homing/homing.h"
#include "ossm/menu/menu.h"
#include "ossm/pages/error.h"
#include "ossm/pages/pairing.h"
#include "ossm/pages/hello.h"
#include "ossm/pages/help.h"
#include "ossm/pages/preflight.h"
#include "ossm/pages/update.h"
#include "services/boardSupply.h"
#include "services/ossmHatMode.h"
#include "ossm/state/ble.h"
#include "ossm/state/network.h"
#include "ossm/pages/wifi.h"
#include "ossm/pattern_controls/pattern_controls.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/simple_penetration/simple_penetration.h"
#include "ossm/streaming/streaming.h"
#include "ossm/state/calibration.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/stroke_engine/stroke_engine.h"
#include "services/communication/mqtt.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "force_limit_logic.h"
#include "ossm/state/error.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/wm.h"
#include "utils/random.h"

void ossmDrawHello() {
    pages::drawHello();
}

void ossmDrawHoming() {
    if (belt_tension_test::takeRehomeNotice()) {
        pages::drawBeltRehoming();
        return;
    }
    if (boardSupply::warningShown()) {
        pages::drawLowSupply();
        return;
    }
    pages::drawHoming();
}

void ossmDismissLowSupply() {
    if (!boardSupply::warningShown()) return;
    boardSupply::dismiss();
    pages::drawHoming();
}

void ossmDrawMenu() {
    forceLimit::rest();
    menu::drawMenu();
}

void ossmStartHoming() {
    homing::startHoming();
}

void ossmStartSecondHoming(const HomingPassDone &event) {
    homing::startSecondHoming(event.ticket);
}

void ossmSetHomingError(const HomingFailed &event) {
    if (!motorHomingTicketCurrent(event.ticket)) return;
    errorState.message = event.message;
    errorState.rs485 = event.rs485;
}

bool ossmHomingStartupFailed() { return homing::hasTaskCreationFailed(); }

bool ossmHomingTicketCurrent(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}

void ossmDrawPlayControls() {
    play_controls::drawPlayControls();
}

void ossmStartStreaming() {
    streaming::startStreaming();
}

void ossmDrawPatternControls() {
    pattern_controls::drawPatternControls();
}

void ossmDrawPreflight() {
    pages::drawPreflight();
}

// A mode entered over Bluetooth with the knob out of the speed path starts
// stopped and under Bluetooth speed, not at whatever the knob is turned to.
static void startAtBluetoothSpeedZero() {
    if (bleState.startingUnderBluetoothSpeed) writeBleSpeed(0, true);
}

// A mode that opens starts its own session: the play page's timer, stroke
// count and distance, and the values Bluetooth reports, start from zero.
static void startSessionCounters() {
    session.startTime = millis();
    session.strokeCount = 0;
    session.distanceMeters = 0;
}

void ossmResetSettingsStrokeEngine() {
    sessionId = uuid();

    settings.speed = 0;
    settings.speedBLE = std::nullopt;
    startAtBluetoothSpeedZero();
    settings.stroke = 50;
    settings.depth = 10;
    settings.sensation = 50;
    session.playControl = PlayControls::DEPTH;
    // Warm Up Mode is Stroke Engine with a gentle force ceiling already set
    // and the knob on it. Every other entry starts with the ceiling off.
    session.warmUp = session.warmUp && forceLimit::available();
    settings.force = session.warmUp ? force_limit::warmUpPercent : force_limit::offPercent;
    if (session.warmUp) session.playControl = PlayControls::FORCE;
    forceLimit::restart();

    // Prepare the encoder
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    encoder.setEncoderValue(session.warmUp ? settings.force : settings.depth);

    startSessionCounters();
}

void ossmArmWarmUp() { session.warmUp = true; }

bool ossmHasForceLimit() { return forceLimit::available(); }

void ossmStartBeltTension() { belt_tension_test::start(); }

void ossmSelectBeltTension(bool simpleTest) { belt_tension_test::select(simpleTest); }

bool ossmBeltSlipSeen() { return homing::beltSlipSeen(); }

void ossmClearBeltSlip() { homing::clearBeltSlip(); }

void ossmDrawBeltSlipAlert() { pages::drawBeltSlipAlert(); }

void ossmBeltTensionPress() { belt_tension_test::press(); }

void ossmSetBeltTensionAfterHoming(bool resume) { belt_tension_test::setResumeAfterHoming(resume); }

bool ossmBeltTensionAfterHoming() { return belt_tension_test::resumeAfterHoming(); }

bool ossmBeltTensionSlipped() { return belt_tension_test::beltSlippedThisSession(); }

void ossmNoteRehomeAfterSlip() { belt_tension_test::noteRehomeAfterSlip(); }

void ossmResetSettingsSimplePen() {
    sessionId = uuid();

    settings.speed = 0;
    settings.speedBLE = std::nullopt;
    startAtBluetoothSpeedZero();
    settings.stroke = 0;
    settings.depth = 50;
    settings.sensation = 50;
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.playControl = PlayControls::STROKE;

    // Prepare the encoder
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    encoder.setEncoderValue(settings.stroke);

    startSessionCounters();
}

void ossmResetSettingsStreaming() {
    sessionId = uuid();

    settings.speed = 0;
    settings.speedBLE = std::nullopt;
    startAtBluetoothSpeedZero();
    settings.stroke = 50;
    settings.depth = 50;
    settings.sensation = 50;
    settings.buffer = 100;
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.playControl = PlayControls::DEPTH;

    // Prepare the encoder
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    encoder.setEncoderValue(settings.depth);

    startSessionCounters();
}

void ossmIncrementControlStrokeEngine() {
    // Force joins the cycle in Warm Up Mode, and whenever a ceiling is set.
    const bool force = forceLimit::available() &&
                       (session.warmUp || force_limit::enabled(settings.force));
    session.playControl = static_cast<PlayControls>(
        force_limit::nextStrokeEngineControl(session.playControl, force));
    switch (session.playControl) {
        case PlayControls::FORCE:
            encoder.setEncoderValue(settings.force);
            break;
        case PlayControls::STROKE:
            encoder.setEncoderValue(settings.stroke);
            break;
        case PlayControls::DEPTH:
            encoder.setEncoderValue(settings.depth);
            break;
        case PlayControls::SENSATION:
            encoder.setEncoderValue(settings.sensation);
            break;
        default:
            break;
    }
}

void ossmIncrementControlStreaming() {
    session.playControl = static_cast<PlayControls>((session.playControl + 1) % 4);
    switch (session.playControl) {
        case PlayControls::STROKE:
            encoder.setEncoderValue(settings.stroke);
            break;
        case PlayControls::DEPTH:
            encoder.setEncoderValue(settings.depth);
            break;
        case PlayControls::SENSATION:
            encoder.setEncoderValue(settings.sensation);
            break;
        case PlayControls::BUFFER:
            encoder.setEncoderValue(settings.buffer);
            break;
        default:
            break;
    }
};

void ossmStartSimplePenetration() {
    simple_penetration::startSimplePenetration();
}

void ossmStartStrokeEngine() {
    stroke_engine::startStrokeEngine();
}

void ossmEmergencyStop() {
    cancelMotorHomingSession();
}

void ossmDrawHelp() {
    pages::drawHelp();
}

void ossmDrawErrorHelp() {
    pages::drawErrorHelp();
}

void ossmDrawWiFi() {
    pages::drawWiFi();
}

void ossmDrawUpdate() {
    pages::drawUpdate();
}

void ossmDrawNoUpdate() {
    pages::drawNoUpdate();
}

void ossmDrawUpdating() {
    pages::drawUpdating();
}

void ossmDrawUpdateFailed() {
    pages::drawUpdateFailed();
}

void ossmDrawUpdateAvailable() {
    pages::drawUpdateAvailable();
}

void ossmDrawError() {
    forceLimit::rest();
    pages::drawError();
}

void ossmCheckPairing() {
    pages::checkPairing();
}

void ossmDrawPairingSuccess() {
    pages::drawPairingSuccess();
}

void ossmDrawPairingFailed() {
    pages::drawPairingFailed();
}

void ossmClearRemoteMenuAction() {
    bleState.remoteMenuAction = false;
    session.warmUp = false;
    // Back in the menu: the last network job's result is no longer current,
    // and the RADR must not read stale pairing/error fields for the next one.
    networkStatus.clearError();
    networkStatus.clearPairing();
}

void ossmSetNetworkError(const char *code) {
    networkStatus.error = code;
}

void ossmSetHomed(const HomingPassDone &event) {
    completeMotorHomingSession(event.ticket);
}

void ossmSetNotHomed() {
    calibration.isHomed = false;
}

void ossmResetWiFi() {
    wm.resetSettings();
}

bool ossmRs485FallbackOffered() { return pages::rs485FallbackOffered(); }

void ossmRestartWithoutRs485() { restartWithoutOssmHat(errorState.message.c_str()); }

void ossmRestart() {
    ESP.restart();
}
