#pragma once

// The firmware's own answers to RAD BLE (rad_ble.cpp), with its own state
// table, its actions and the older commands (OSSM.cpp) behind them. The radio,
// the screen and the motor are stand-ins, and RadBLE's own server is not here.

#include "ossm/streaming/drawn_pattern.h"  // before Arduino's min()
#include "streaming_logic.h"
#include "ossm/streaming/saved_pattern.h"

// Before Arduino's abs() and round().
#include "ossm/find_depth/find_depth.h"
#include "ossm/pressure_hold/pressure_hold.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/teach/teach.h"
#include "services/driveGuard.h"
#include "services/driveTuning.h"
#include "services/motorSafety.h"
#include "services/stiffness.h"

#include <Arduino.h>

#include <functional>

#include "constants/Menu.h"
#include "ossm/Events.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"

#define ESP_LOGI(tag, format, ...)

#define OSSM_HOMING_HOMING_H
#define OSSM_MENU_MENU_H
#define OSSM_PAGES_ERROR_H
#define OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_HELLO_H
#define OSSM_PAGES_HELP_H
#define OSSM_PAGES_PREFLIGHT_H
#define OSSM_PAGES_UPDATE_H
#define OSSM_PAGES_WIFI_H
#define OSSM_PAGES_HEALTH_H
#define OSSM_PAGES_STIFFNESS_H
#define OSSM_SOFTWARE_BOARD_SUPPLY_H
#define OSSM_SIMPLE_PENETRATION_H
#define OSSM_STREAMING_H
#define OSSM_STROKE_ENGINE_STROKE_ENGINE_H
#define LOCKBOX_MQTT_H
#define OSSM_NIMBLE_H
#define OSSM_SOFTWARE_ENCODER_H
#define SOFTWARE_STEPPER_H
#define OSSM_WM_H
#define RANDOM_H
#define STROKE_ENGINE_HELPER_H

enum PlayControls { STROKE, DEPTH, SENSATION, BUFFER, FORCE };

namespace pages {
void drawHello() {}
void drawHoming() {}
void drawPreflight() {}
void drawHelp() {}
void drawErrorHelp() {}
void drawWiFi() {}
void drawPairingWiFi() {}
void drawUpdateWiFi() {}
void drawUpdate() {}
void drawNoUpdate() {}
void drawUpdating() {}
void drawUpdateFailed() {}
void drawUpdateAvailable() {}
void drawError() {}
void checkPairing() {}
void drawPairingSuccess() {}
void failPairing() {}
void failPairingOffline() {}
bool isCurrentPairingWindow(uint32_t) { return true; }
void drawBeltRehoming() {}
void drawBeltSlipAlert() {}
void drawBeltSlipped() {}
void drawLowSupply() {}
void drawStiffness() {}
void drawHealth(bool) {}
bool withoutHatOffered() { return false; }
}  // namespace pages
namespace homing {
int runs = 0;
void startHoming() { ++runs; }
void startSecondHoming(homing_session::Ticket) {}
bool hasTaskCreationFailed() { return false; }
bool beltSlipSeen() { return false; }
void clearBeltSlip() {}
}  // namespace homing
namespace menu {
void drawMenu();
void noteModeHoming(int, bool) {}
}  // namespace menu
namespace simple_penetration {
void startSimplePenetration() {}
}
namespace streaming {
void startStreaming() {}
}
namespace stroke_engine {
void startStrokeEngine() {}
}
namespace forceLimit {
bool hatInstalled = false;
bool available() { return hatInstalled; }
void restart() {}
void rest() {}
uint16_t pressureCapRegister() { return 0; }
}  // namespace forceLimit
namespace boardSupply {
bool warningShown() { return false; }
void dismiss() {}
}  // namespace boardSupply
bool ossmPressedOnDevice() { return false; }
bool motorHomingTicketCurrent(MotorHomingTicket) { return true; }
bool completeMotorHomingSession(MotorHomingTicket) { return true; }
std::function<void()> whenTheMotorStops;  // for a test that looks at that moment
void cancelMotorHomingSession() {
    if (whenTheMotorStops) whenTheMotorStops();
}

struct {
    void setBoundaries(long, long, bool) {}
    void setAcceleration(unsigned long) {}
    void setEncoderValue(long) {}
    long readEncoder() { return 0; }
} encoder;
struct {
    void resetSettings() {}
} wm;
struct {
    void restart() {}
} fakeEsp;
#define ESP fakeEsp
String sessionId;
String uuid() { return ""; }

Menu ossmGetMenuOption();

// The features of a drive on RS-485 and of an OSSM HAT.
namespace belt_tension_test {
void select(bool) {}
void start() {}
void press() {}
void setResumeAfterHoming(bool) {}
bool resumeAfterHoming() { return false; }
bool beltSlippedThisSession() { return false; }
void forgetSlip() {}
void noteRehomeAfterSlip() {}
bool takeRehomeNotice() { return false; }
}  // namespace belt_tension_test
namespace drive_lab {
void start() {}
void press() {}
void back() {}
}  // namespace drive_lab
namespace find_depth {
void start() {}
void press() {}
void forget() {}
void leave() {}
bool leaving() { return false; }
bool takeDepthPercent(auto_depth::Target, float, float &) { return false; }
}  // namespace find_depth
namespace pressure_hold {
void start() {}
void press() {}
void release() {}
void leave(bool) {}
void slack() {}
bool leaving() { return false; }
}  // namespace pressure_hold
namespace teach {
void start() {}
void press() {}
void again() {}
void leave(bool) {}
bool leaving() { return false; }
bool takeTaughtWindow(int, float &, float &) { return false; }
}  // namespace teach
namespace driveGuard {
void setPlaying(bool) {}
}
namespace driveTuning {
void restore() {}
}
namespace stiffness {
void store() {}
void play(bool) {}
void rest() {}
}  // namespace stiffness
namespace streaming {
PatternCatalog getPatternCatalog() { return {}; }
}
[[noreturn]] void restartWithoutOssmHat(const char *) { std::abort(); }
bool motorSafetyEventCurrent(uint64_t) { return true; }
void logHomeDropped(const char *) {}

#define ARDUINOJSON_ENABLE_ARDUINO_STRING 1
#include <ArduinoFake.h>
#include <ArduinoJson.h>
#include <RadBle.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>

#include <cmath>
#include <optional>
#include <string>
#include <utility>

// ---------------------------------------------------------------------------
// What the requests reach besides the actions.
// ---------------------------------------------------------------------------
#define OSSM_SOFTWARE_BOARD_H
#define OSSM_SOFTWARE_LED_H
#define OSSM_SOFTWARE_DISPLAY_H
#define OSSM_HEADERBAR_H
#define OSSM_COMMUNICATION_WIFI_JOIN_HPP
#define OSSM_STATE_STATE_H
#define FIRMWARE_TRACK "staging"
#define ESP_LOGW(tag, format, ...)
#define ESP_LOGD(tag, format, ...)
#define analogRead(pin) 0
#define digitalRead(pin) 1
struct SilentSerial {
    template <class Value> void println(const Value &) {}
    template <class... Values> void printf(const char *, const Values &...) {}
} silentSerial;
#define Serial silentSerial

namespace fake {
bool drawing = false;  // a drawn pattern plays: its pulses wait in the queue
bool knobDown = true;
}  // namespace fake

NimBLEServer *pServer = nullptr;
bool USE_SPEED_KNOB_AS_LIMIT = true, USE_LATENCY_COMPENSATION = false;
struct {
    uint8_t r, g, b;
} leds[1];
void setLEDColor(uint8_t, uint8_t, uint8_t) {}
void setLEDOff() {}

namespace menu {
struct WiredPatternChoice {};
void drawMenu() {}
void drawSavedPatterns() {}
bool confirmSavedPattern() { return false; }
}  // namespace menu

// services/display.h and components/HeaderBar.h, with a picture that nobody sees.
#include "ui.h"
bool showHeaderIcons = true;
SemaphoreHandle_t displayMutex;
struct {
    u8g2_t *getU8g2() { return &u8g2; }
    u8g2_t u8g2;
} display;
uint32_t claimScreen() { return 0; }
bool ownsScreen(uint32_t) { return false; }
void flushDisplay() {}

// The pulse library and what stands around it.
#define FASTACCELSTEPPER_H
#define FAS_TIMING_TEST_H
#define SOFTWARE_STEPPER_H
struct FastAccelStepper {
    bool isRunning() const { return false; }
    int targetPos() const { return 0; }
};
enum class StepperFrame { Native, StrokeEngine } stepperFrame = StepperFrame::Native;
struct MotionAxis;
MotionAxis *stepper = nullptr;
FastAccelStepper *getMotorPulseStepper() { return nullptr; }
struct MotorMotionStatus {
    bool serial, frameReady, moving, pending;
    uint32_t requestedStepsPerSecond, requestedAcceleration;
    uint16_t maximumSpeedRpm, accelerationRpmPerSecond;
    int32_t commandTarget;
    float followingLimitMm;
};
#define MOTION_AXIS_H

// The motor, its feedback and the OSSM HAT.
#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
float getMotorPositionMm() { return 0; }
bool motorPositionUsesRs485() { return false; }
bool readMotorCurrentAmps(float &) { return false; }
bool readMotorVoltageVolts(float &) { return false; }
bool ossmHatDetected() { return forceLimit::hatInstalled; }
ossm_hat_presence::Report getOssmHatPresence() { return {}; }
bool readOssmHatControlSnapshot(OssmHatControlSnapshot &) { return false; }
ossm_hat_mode::Mode ossmHatBootMode() { return {}; }
void disarmMotorSafety() {}
const char *motorSafetyReason() { return ""; }
MotorSafetyStatus getMotorSafetyStatus() { return {}; }
MotorMotionStatus getMotorMotionStatus() { return {}; }
bool resetMotorSafetyAfterReview() { return true; }
namespace motor {
bool hasHat() { return forceLimit::hatInstalled; }
bool reservesPin(int) { return false; }
float getPositionMm() { return 0; }
float getCurrent() { return 0; }
float getVoltage() { return 0; }
int getAlarm() { return 0; }
}  // namespace motor
namespace forceLimit {
Status status() { return {}; }
int loadPercent() { return 0; }
}  // namespace forceLimit
namespace driveGuard {
bool hot() { return false; }
Status status() { return {}; }
}  // namespace driveGuard
// What a state message holds of the features on trial. A release image, and so
// this test, never asks, and only GCC wants an answer all the same.
void stiffness::setPercent(int, bool) {}
int stiffness::percent() { return 0; }
stiffness::Status stiffness::status() { return {}; }
pressure_hold::Status pressure_hold::status() { return {}; }
teach::Status teach::status() { return {}; }
find_depth::Status find_depth::status() { return {}; }
#include "ossm/ramp_test/ramp_test.h"
namespace ramp_test {
bool offered() { return false; }
void drawChooser() {}
void choose() {}
void start() {}
void skipStep() {}
}  // namespace ramp_test

// Streaming's patterns: whether one plays, and nothing of how.
namespace streaming {
void cancelDrawnPattern() { fake::drawing = false; }
void requestDrawnPatternStop() { fake::drawing = false; }
bool cancelRemoteDrawnPattern() { return fake::drawing = false; }
bool patternOwnerCurrent(const PatternReferenceLost &) { return true; }
PatternStatus drawnPatternStatus() { return {}; }
PatternStart drawnPatternStartStatus(uint64_t) { return PatternStart::Accepted; }
bool hasSavedPattern() { return false; }
bool getSavedPattern(SavedPattern &, int, drawn_pattern::Modifiers *) { return false; }
void storePatternInMenu(const SavePattern &) {}
void selectPatternInMenu(const SelectPattern &) {}
}  // namespace streaming

// The other pages, and what Bluetooth pairing does.
namespace play_controls {
void drawPlayControls() {}
void setRemoteControl(PlayControls, float) {}
void setRemoteForce(float) {}
}  // namespace play_controls
namespace pattern_controls {
void drawPatternControls() {}
}
void ossmStartUpdate() {}
void ossmStartInstall() {}
void ossmOpenBluetoothPairing() {}
void ossmCloseBluetoothPairing() {}
void ossmDrawBluetoothPairing() {}
void ossmDrawForgetBluetooth() {}
void ossmForgetBluetooth() {}
#include "services/communication/ble_pairing.h"
radble::PairingCallbacks ble_pairing::callbacks() { return {}; }

// RadBle.cpp, as far as a request needs it.
namespace radble {
Result Result::success(const String &json) { return {true, "ok", "", json}; }
Result Result::failure(const char *code, const char *message) { return {false, code, message, "{}"}; }
Server::Server() {}
bool Server::begin(NimBLEServer *, const Config &) { return true; }
}  // namespace radble

#include "constants/UserConfig.h"
bool UserConfig::displayMetric = true;
std::atomic<float> UserConfig::afterHomingPositionMm{0};
#include "services/communication/queue.h"
TargetQueue targetQueue;

// ossm/pages/pairing.h
#include "pairing_session.h"
namespace pages {
pairing_session::Phase pairingPhase() { return {}; }
String pairingCodeOnScreen() { return ""; }
}  // namespace pages

// Who built the image is known on a board only.
#include "FirmwareProvenance.h"
namespace firmware::provenance {
std::string currentTokenId() { return ""; }
struct Snapshot {
    const char *origin = "", *keyId = "", *provenanceId = "", *imageSha256 = "", *token = "";
};
Snapshot runningSnapshot(const char *, const char *, const char *, const char *) { return {}; }
}  // namespace firmware::provenance

// services/communication/wifi_join.hpp and services/wm.h
#include "wifi_window.h"
wifi_window::Verdict bleWifiWriteVerdict() { return wifi_window::Verdict::Allow; }
void restartOfflineWait() {}

#include "ossm/state/network.h"
ErrorState errorState;
CalibrationState calibration;
NetworkStatus networkStatus;
#include "../../src/ossm/state/menu.cpp"
#include "../../src/ossm/state/motion.cpp"
#include "../../src/ossm/state/session.cpp"

// ---------------------------------------------------------------------------
// The firmware's own state table, actions and commands.
// ---------------------------------------------------------------------------
Menu ossmGetMenuOption() {
    return static_cast<Menu>(menuState.remotePick.pressed(static_cast<int>(menuState.currentOption)));
}
bool ossmMotorSafetyEventCurrent(const MotorSafetyFault &) { return true; }
bool ossmIsStrokeTooShort() { return false; }
bool ossmIsPreflightSafe() { return fake::knobDown; }
bool ossmIsNotHomed() { return !calibration.isHomed; }

#include "ossm/state/machine.h"

using Machine = sml::sm<OSSMStateMachine, sml::testing>;
Machine *stateMachine = nullptr;

#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/state/actions.cpp"

// services/communication/nimble.cpp
#include "services/communication/motion_link.h"
void noteBleMotionCommand(uint16_t connection, const std::string &command) {
    static motion_link::Owner owner;
    owner.takeCommand(connection, command, [] { streaming::cancelDrawnPattern(); });
}
void stopForExpiredLease(uint16_t) {}
bool setLeasedBleSpeed(uint16_t, float value, bool) { return writeBleSpeed(value, true), true; }
bool setLeasedBleSensation(uint16_t, uint8_t) { return true; }
bool renewBlePattern(uint16_t) { return true; }
streaming::PatternStart startBlePattern(uint16_t, const char *, size_t, uint32_t, drawn_pattern::SampleFormat,
                                        std::unique_ptr<drawn_pattern::Modifiers>) {
    return streaming::PatternStart::Accepted;
}

#undef min
#undef max
#undef round
#undef abs
#include "../../src/ossm/OSSM.cpp"
#define isEmpty() length() == 0
#include "../../src/services/communication/rad_ble.cpp"
#undef isEmpty
