#pragma once

// The firmware's own answers to RAD BLE (rad_ble.cpp), with its own state
// table, its actions and the older commands (OSSM.cpp) behind them. The radio,
// the screen and the motor are stand-ins. RadBLE's own server is not here:
// whether a client may ask at all is in test_controller_lease.

#include "ossm/streaming/drawn_pattern.h"  // before Arduino's min()
#include "streaming_logic.h"
#include "ossm/streaming/saved_pattern.h"

#include "support/firmware_actions.h"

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
#define ESP_LOGE(tag, format, ...)
#define ESP_LOGW(tag, format, ...)
#define FPSTR(text) (text)
#define ESP_LOGD(tag, format, ...)
#define analogRead(pin) 0
#define digitalRead(pin) 1
struct SilentSerial {
    template <class Value> void println(const Value &) {}
    template <class... Values> void printf(const char *, const Values &...) {}
} silentSerial;
#define Serial silentSerial

namespace fake {
bool drawing = false;     // a drawn pattern plays: its pulses wait in the queue
bool ownDrawing = false;  // it was started on the OSSM itself
bool braking = false;     // it brakes along its path, and then it is over
bool hot = false;      // the motor has to cool down before the next mode
bool knobDown = true;
driveGuard::Stop stop = driveGuard::Stop::None;
bool joining = false;  // a network is being tried
}  // namespace fake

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
#include "MotionAxis.h"
MotionAxis *stepper = nullptr;
FastAccelStepper *getMotorPulseStepper() { return nullptr; }
#define MOTION_AXIS_H

// The motor, its feedback and the OSSM HAT.
#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
#include "ossm/ramp_test/ramp_test.h"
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
bool hot() { return fake::hot; }
Status status() { return {}; }
Stop takeStop() { return std::exchange(fake::stop, Stop::None); }
void putBackStop(Stop stop) { fake::stop = stop; }
const char *alarmText() { return ""; }
}  // namespace driveGuard
// What a state message holds of the features on trial. A release image, and so
// this test, never asks, and only GCC wants an answer all the same.
void stiffness::setPercent(int, bool) {}
int stiffness::percent() { return 0; }
stiffness::Status stiffness::status() { return {}; }
pressure_hold::Status pressure_hold::status() { return {}; }
teach::Status teach::status() { return {}; }
find_depth::Status find_depth::status() { return {}; }
namespace ramp_test {
bool offered() { return false; }
void drawChooser() {}
void choose() {}
void start() {}
void skipStep() {}
}  // namespace ramp_test

// Streaming's patterns: whether one plays, and nothing of how.
namespace streaming {
void cancelDrawnPattern() { fake::drawing = fake::braking = false; }
void requestDrawnPatternStop() { cancelDrawnPattern(); }
void brakeDrawnPattern(const char *) { fake::braking = fake::drawing; }
bool brakeForLostController() { return fake::braking = fake::drawing; }
bool cancelRemoteDrawnPattern() { return !fake::ownDrawing && brakeForLostController(); }
bool drawnPatternActive() { return fake::drawing; }
bool patternOwnerCurrent(const PatternReferenceLost &) { return true; }
PatternStatus drawnPatternStatus() { return {}; }
PatternStart drawnPatternStartStatus(uint64_t) { return PatternStart::Accepted; }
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
void Server::onConnect(uint16_t) {}
void Server::onDisconnect(uint16_t) {}
void Server::onStateSubscribe(uint16_t, uint16_t) {}
uint32_t Server::onPassKeyDisplay() { return 0; }
void Server::onConfirmPassKey(NimBLEConnInfo &, uint32_t) {}
void Server::onAuthenticationComplete(NimBLEConnInfo &) {}
void Server::publishStateNotification(const String &) {}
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
wifi_window::Verdict bleWifiWriteVerdict() {
    return fake::joining ? wifi_window::Verdict::BusyJoining : wifi_window::Verdict::Allow;
}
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
#include "ossm/state/ble.h"
namespace guards {
constexpr auto currentSafetyFault = [](const MotorSafetyFault &) { return true; };
constexpr auto isStrokeTooShort = [] { return false; };
constexpr auto isOption = [](Menu option) { return [option] { return ossmGetMenuOption() == option; }; };
constexpr auto isPreflightSafe = [] { return fake::knobDown; };
constexpr auto isNotHomed = [] { return !calibration.isHomed; };
constexpr auto isOnline = [] { return WiFiClass::online; };
constexpr auto needsWifi = [] { return bleState.remoteMenuAction; };
constexpr auto setupLocked = [] { return false; };
constexpr auto windowPaired = [](const PairingEnded &event) { return event.paired; };
constexpr auto windowFailed = [](const PairingEnded &event) { return !event.paired; };
}  // namespace guards

#include "ossm/state/machine.h"

using Machine = sml::sm<OSSMStateMachine, sml::testing>;
Machine *stateMachine = nullptr;

#include "../../src/ossm/state/ble.cpp"
#include "../../src/ossm/state/settings.cpp"
#include "../../src/ossm/state/actions.cpp"

// What services/communication/nimble.cpp hands on to the older characteristics.
#define OSSM_COMMUNICATION_COMMAND_HPP
#define OSSM_CONFIG_HPP
#define OSSM_GPIO_HPP
#define OSSM_COMMUNICATION_PAIRING_HPP
#define OSSM_PATTERNS_HPP
#define OSSM_COMMUNICATION_RENAME_HPP
#define OSSM_COMMUNICATION_STATE_HPP
#define OSSM_COMMUNICATION_WIFI_HPP
#undef OSSM_NIMBLE_H  // support/firmware_actions.h leaves it out
#include "services/communication/nimble.h"
#include "services/feedbackTiming.h"
#define WITHOUT_CHARACTERISTIC(init) \
    NimBLECharacteristic *init(NimBLEService *, const NimBLEUUID &) { return nullptr; }
WITHOUT_CHARACTERISTIC(initCommandCharacteristic)
WITHOUT_CHARACTERISTIC(initSpeedKnobConfigCharacteristic)
WITHOUT_CHARACTERISTIC(initLatencyCompensationConfigCharacteristic)
WITHOUT_CHARACTERISTIC(initWiFiConfigCharacteristic)
WITHOUT_CHARACTERISTIC(initRenameConfigCharacteristic)
WITHOUT_CHARACTERISTIC(initStateCharacteristic)
WITHOUT_CHARACTERISTIC(initPatternsCharacteristic)
WITHOUT_CHARACTERISTIC(initPatternDataCharacteristic)
WITHOUT_CHARACTERISTIC(initGPIOCharacteristic)
WITHOUT_CHARACTERISTIC(initPairingCharacteristic)
std::string getDeviceName() { return ""; }
void pulseForCommunication() {}
void feedbackTimingMilestone(feedback_timing::Milestone) {}
void mqttCentralLinked(bool) {}
MessageQueue messageQueue;
namespace streaming {
bool applyLeasedBleSpeed(motion_link::Owner &, uint16_t, float, bool) { return true; }
bool applyLeasedBleSensation(const motion_link::Owner &, uint16_t, uint8_t) { return true; }
bool renewDrawnPattern(uint64_t) { return true; }
PatternStart startOwnedDrawnPattern(const char *, size_t, uint32_t, uint64_t, bool, drawn_pattern::SampleFormat,
                                    std::unique_ptr<drawn_pattern::Modifiers>) {
    fake::drawing = true;
    return PatternStart::Accepted;
}
}  // namespace streaming
bool runStoppedMotorStorage(MotorHomingAction action, void *context) { return action(context); }
#include "services/communication/pattern_sync.h"
void patternSyncSlotsChanged() {}

#undef min
#undef max
#undef round
#undef abs
#include "../../src/ossm/OSSM.cpp"
#define isEmpty() length() == 0
#include "../../src/services/communication/rad_ble.cpp"
#undef isEmpty
#include "../../src/services/communication/nimble.cpp"
#define getPatternCatalog catalogOfSavedDrawings  // support/firmware_actions.h has one
#include "../../src/ossm/streaming/saved_pattern.cpp"
#undef getPatternCatalog

// ossm/pages/health.cpp: how play ends when the motor is too hot.
#define drawHealth drawHealthPage
#include "../../src/ossm/pages/health.cpp"
#undef drawHealth
