#include "actions.h"

#include "ossm/drive_lab/drive_lab.h"
#include "ossm/pressure_hold/pressure_hold.h"
#include "ossm/teach/teach.h"
#include "ossm/find_depth/find_depth.h"
#include "ossm/belt_tension/belt_tension.h"
#include "ossm/homing/homing.h"
#include "ossm/menu/menu.h"
#include "ossm/pages/error.h"
#include "ossm/pages/stiffness.h"
#include "ossm/pages/health.h"
#include "ossm/pages/pairing.h"
#include "ossm/pages/hello.h"
#include "ossm/pages/help.h"
#include "ossm/pages/preflight.h"
#include "ossm/pages/update.h"
#include "services/boardSupply.h"
#include "services/newVersion.h"
#include "services/restAgain.h"
#include "services/ossmHatMode.h"
#include "services/restartRest.h"
#include "ossm/state/ble.h"
#include "ossm/state/bluetooth.h"
#include "ossm/state/guards.h"
#include "ossm/state/network.h"
#include "ossm/pages/wifi.h"
#include "ossm/pattern_controls/pattern_controls.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/simple_penetration/simple_penetration.h"
#include "ossm/streaming/streaming.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/state/calibration.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/stroke_engine/stroke_engine.h"
#include "services/communication/mqtt.h"
#include "services/communication/nimble.h"
#include "services/encoder.h"
#include "services/driveTuning.h"
#include "services/stiffness.h"
#include "services/driveGuard.h"
#include "services/forceLimit.h"
#include "force_limit_logic.h"
#include "ossm/state/error.h"
#include "services/stepper.h"
#include "services/motorSafety.h"
#include "services/wm.h"
#include "utils/random.h"
#include "constants/Config.h"

#include <cmath>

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
    driveGuard::setPlaying(false);
    forceLimit::rest();
    stiffness::rest();
    driveTuning::restore();
    // A Stiffness change made over Bluetooth during play (or here) is kept.
    stiffness::store();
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
    errorState.set(event.message, event.motorSilent);
}

bool ossmHomingStartupFailed() { return homing::hasTaskCreationFailed(); }

bool ossmHomingTicketCurrent(homing_session::Ticket ticket) {
    return motorHomingTicketCurrent(ticket);
}

void ossmDrawPlayControls() {
    play_controls::drawPlayControls();
}

void ossmStartStreaming() {
    restartRest::modeStarts();
    // The drive guard limits moves while play runs (services/driveGuard.h).
    driveGuard::setPlaying(true);
    streaming::startStreaming();
    // The Stiffness setting is written once the carriage rests.
    stiffness::play();
}

void ossmDrawPatternControls() {
    pattern_controls::drawPatternControls();
}

void ossmDrawPreflight() {
    pages::drawPreflight();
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

    resetSpeedForModeStart();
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
    // A depth found by touch (src/ossm/find_depth) starts every session on
    // the rail it was found on.
    {
        float depth = 0;
        if (find_depth::takeDepthPercent(auto_depth::Target::StrokeEngine,
                                         std::fabs(calibration.measuredStrokeSteps / Config::Driver::stepsPerMM), depth))
            settings.depth = depth;
    }

    // Prepare the encoder
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    encoder.setEncoderValue(session.warmUp ? settings.force : settings.depth);

    startSessionCounters();
}

void ossmArmWarmUp() { session.warmUp = true; }

void ossmNoteModeHoming() {
    menu::noteModeHoming(static_cast<int>(ossmGetMenuOption()), ossmPressedOnDevice());
}

bool ossmHasForceLimit() { return forceLimit::available(); }

void ossmStartBeltTension() {
    restartRest::modeStarts();
    // An alarm of the servo or a hot motor ends the test as it ends play.
    driveGuard::setPlaying(true);
    belt_tension_test::start();
}

void ossmSelectBeltTension(bool simpleTest) { belt_tension_test::select(simpleTest); }

bool ossmBeltSlipSeen() { return homing::beltSlipSeen(); }

void ossmClearBeltSlip() { homing::clearBeltSlip(); }

void ossmDrawBeltSlipAlert() { pages::drawBeltSlipAlert(); }

void ossmBeltTensionPress() { belt_tension_test::press(); }

void ossmSetBeltTensionAfterHoming(bool resume) { belt_tension_test::setResumeAfterHoming(resume); }

bool ossmBeltTensionAfterHoming() { return belt_tension_test::resumeAfterHoming(); }

bool ossmBeltTensionSlipped() { return belt_tension_test::beltSlippedThisSession(); }

void ossmDrawBeltSlipped() { pages::drawBeltSlipped(); }

void ossmNoteRehomeAfterSlip() { belt_tension_test::noteRehomeAfterSlip(); }

bool ossmRestsAfterRestart() { return restartRest::waitsForPress() || newVersion::rests(); }

void ossmDrawRestarted() { pages::drawRestarted(); }

bool ossmUpdateUndone() { return newVersion::undone() != nullptr; }

void ossmShowUpdateUndone() {
    networkStatus.error = "update-undone";
    pages::drawUpdateFailed();
    newVersion::undoneShown();
}

void ossmReadUpdateFailed() {
    if (ossmPressedOnDevice()) newVersion::undoneRead();
}

void ossmResetSettingsSimplePen() {
    sessionId = uuid();

    resetSpeedForModeStart();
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

    resetSpeedForModeStart();
    settings.stroke = 50;
    settings.depth = 50;
    settings.sensation = 50;
    settings.buffer = 100;
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.playControl = PlayControls::DEPTH;
    // A depth found by touch (src/ossm/find_depth); a stroke just taught
    // (below) still wins with its own window.
    {
        float depth = 0;
        if (find_depth::takeDepthPercent(auto_depth::Target::Streaming,
                                         std::fabs(calibration.measuredStrokeSteps / Config::Driver::stepsPerMM), depth))
            settings.depth = depth;
    }
    // A stroke just taught by hand plays where it was recorded: its Depth and
    // Stroke, once (src/ossm/teach).
    {
        float depth = 0;
        float stroke = 0;
        if (teach::takeTaughtWindow(streaming::getPatternCatalog().selected, depth, stroke)) {
            settings.depth = depth;
            settings.stroke = stroke;
        }
    }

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
    restartRest::modeStarts();
    // The drive guard limits moves while play runs (services/driveGuard.h).
    driveGuard::setPlaying(true);
    simple_penetration::startSimplePenetration();
    // The Stiffness setting is written once the carriage rests.
    stiffness::play();
}

void ossmStartStrokeEngine() {
    restartRest::modeStarts();
    // The drive guard limits moves while play runs (services/driveGuard.h).
    driveGuard::setPlaying(true);
    stroke_engine::startStrokeEngine();
    // The Stiffness setting is written once the carriage rests.
    stiffness::play();
}

void ossmEmergencyStop() {
    driveGuard::setPlaying(false);
    // A constant-pressure hold leaves its carriage pressing (a servo keeps
    // pressing, enable pin or not): the cap goes to the least at once. Does
    // nothing unless the hold set a cap.
    if (forceLimit::pressureCapRegister() != 0) pressure_hold::slack();
    cancelMotorHomingSession();
    stiffness::rest();
    driveTuning::restore();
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

void ossmDrawPairingWiFi() {
    pages::drawPairingWiFi();
}

void ossmDrawUpdateWiFi() {
    pages::drawUpdateWiFi();
}

void ossmDrawWiFiClosed() {
    pages::drawWiFiClosed();
}

void ossmDrawWiFiJoin() {
    pages::drawWiFiJoin();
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
    driveGuard::setPlaying(false);
    forceLimit::rest();
    stiffness::rest();
    driveTuning::restore();
    pages::drawError();
}

void ossmCheckPairing() {
    pages::checkPairing();
}

void ossmDrawPairingSuccess() {
    pages::drawPairingSuccess();
}

void ossmFailPairing() {
    pages::failPairing();
}

void ossmFailPairingOffline() {
    pages::failPairingOffline();
}

bool ossmPairingWindowEnded(const PairingEnded &event, bool paired) {
    return event.paired == paired && pages::isCurrentPairingWindow(event.window);
}

void ossmClearRemoteMenuAction() {
    noteMenuOpened();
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
    if (!calibration.isHomed) return;
    belt_tension_test::forgetSlip();
    restartRest::homed();
    newVersion::homed();
    restAgain::homed();
}

void ossmSetNotHomed() {
    if (calibration.isHomed) {
        // A Stop from the app or the wired remote, a long press, a
        // home request or a motor-safety fault: the state machine's own
        // drop. Naming the state it left shows which.
        String state;
        if (stateMachine != nullptr)
            stateMachine->visit_current_states([&state](auto s) { state = s.c_str(); });
        char why[64];
        snprintf(why, sizeof(why), "stop/long press/home/fault in %s", state.c_str());
        calibration.isHomed = false;
        logHomeDropped(why);
        return;
    }
    calibration.isHomed = false;
}

void ossmResetWiFi() { forgetWiFi(); }

bool ossmWithoutHatOffered() { return pages::withoutHatOffered(); }

void ossmRestartWithoutHat() { restartWithoutOssmHat(errorState.message.c_str()); }

void ossmRestart() {
    ESP.restart();
}

void ossmDrawStiffness() { pages::drawStiffness(); }

void ossmDrawHealth() { pages::drawHealth(false); }

void ossmDrawCoolDown() {
    driveGuard::setPlaying(false);
    forceLimit::rest();
    stiffness::rest();
    driveTuning::restore();
    pages::drawHealth(true);
}

void ossmStartDriveLab() {
    restartRest::modeStarts();
    drive_lab::start();
}

void ossmDriveLabPress() { drive_lab::press(); }

void ossmDriveLabBack() { drive_lab::back(); }

void ossmResetSettingsPressureHold() {
    sessionId = uuid();
    resetSpeedForModeStart();
    // Past 5 mm (25 % of 20), steady, half swing. Force Limit off: the hold
    // sets the cap itself.
    settings.depth = 25;
    settings.sensation = 50;
    settings.stroke = 50;
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.playControl = PlayControls::DEPTH;
    session.startTime = millis();
}

void ossmStartPressureHold() {
    restartRest::modeStarts();
    // The drive guard limits moves while play runs (services/driveGuard.h).
    driveGuard::setPlaying(true);
    pressure_hold::start();
    // The Stiffness setting is written once the carriage rests: a hold's
    // turn-rounds are its pressing, not a stroke's end.
    stiffness::play(false);
}

void ossmPressureHoldPress() { pressure_hold::press(); }

void ossmPressureHoldRelease() { pressure_hold::release(); }

void ossmPressureHoldLeave(bool unhome) { pressure_hold::leave(unhome); }

void ossmPressureHoldSlack() { pressure_hold::slack(); }

bool ossmPressureHoldLeaving() { return pressure_hold::leaving(); }

bool ossmPressureHoldLeftCurrent(const PressureHoldLeft &event) {
    return motorSafetyEventCurrent(event.revision);
}

void ossmStartTeach() {
    restartRest::modeStarts();
    sessionId = uuid();
    resetSpeedForModeStart();
    // Force Limit off: teach by hand holds the cap at its least itself.
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.startTime = millis();
    // The drive guard watches temperature, supply and alarms while it runs.
    driveGuard::setPlaying(true);
    teach::start();
}

void ossmTeachPress() { teach::press(); }

void ossmTeachAgain() { teach::again(); }

void ossmTeachLeave(bool unhome) { teach::leave(unhome); }

bool ossmTeachLeaving() { return teach::leaving(); }

bool ossmTeachLeftCurrent(const TeachLeft &event) {
    return motorSafetyEventCurrent(event.revision);
}

void ossmStartFindDepth() {
    restartRest::modeStarts();
    sessionId = uuid();
    resetSpeedForModeStart();
    // Force Limit off: Find Depth sets the cap itself (Warm Up Mode's).
    settings.force = force_limit::offPercent;
    forceLimit::restart();
    session.startTime = millis();
    driveGuard::setPlaying(true);
    find_depth::start();
    // The Stiffness setting's gains, written once the carriage rests (never
    // at a turn-round mid-search): a touch measures with the gains play
    // will use.
    stiffness::play(false);
}

void ossmFindDepthPress() { find_depth::press(); }

void ossmFindDepthForget() { find_depth::forget(); }

void ossmFindDepthLeave() { find_depth::leave(); }

bool ossmFindDepthLeaving() { return find_depth::leaving(); }

bool ossmFindDepthLeftCurrent(const FindDepthLeft &event) {
    return motorSafetyEventCurrent(event.revision);
}
