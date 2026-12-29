#pragma once

// The state machine's actions on a desk: what ossm/state/actions.cpp includes,
// without the pages, the motor and the radio it also reaches. A test includes
// this and then the firmware's own ble.cpp, settings.cpp and actions.cpp.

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
#include <vector>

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
#define OSSM_STATE_GUARDS_H
#define OSSM_SIMPLE_PENETRATION_H
#define OSSM_STREAMING_H
#define OSSM_STROKE_ENGINE_STROKE_ENGINE_H
#define LOCKBOX_MQTT_H
#define OSSM_NIMBLE_H
#define OSSM_SERVICES_NEW_VERSION_H
#define OSSM_SERVICES_REST_AGAIN_H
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
void drawWiFiClosed() {}
void drawWiFiJoin() {}
void failPairing() {}
void failPairingOffline() {}
bool isCurrentPairingWindow(uint32_t) { return true; }
void drawBeltRehoming() {}
void drawBeltSlipAlert() {}
void drawBeltSlipped() {}
void drawRestarted() {}
void drawLowSupply() {}
void drawStiffness() {}
void drawHealth(bool) {}
bool withoutHatOffered() { return false; }
}  // namespace pages
void forgetWiFi() {}
namespace newVersion {
bool rests() { return false; }
void homed() {}
const char *undone() { return nullptr; }
void undoneShown() {}
void undoneRead() {}
}  // namespace newVersion
namespace restAgain { void homed() {} }
// services/restartRest.cpp notes in flash that a mode is open. How often it was
// told so, and how often by the time each mode started.
int modeNotes = 0;
std::vector<int> notesAtStart;
void modeBegins() { notesAtStart.push_back(modeNotes); }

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
void startSimplePenetration() { modeBegins(); }
}
namespace streaming {
void startStreaming() { modeBegins(); }
}
namespace stroke_engine {
void startStrokeEngine() { modeBegins(); }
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
    void restart() {}
} fakeEsp;
#define ESP fakeEsp
String sessionId;
String uuid() { return ""; }

Menu ossmGetMenuOption();

// services/communication/nimble.h
void resetSpeedForModeStart();
void noteMenuOpened();

// The features of a drive on RS-485 and of an OSSM HAT.
namespace belt_tension_test {
void select(bool) {}
void start() { modeBegins(); }
void press() {}
void setResumeAfterHoming(bool) {}
bool resumeAfterHoming() { return false; }
bool beltSlippedThisSession() { return false; }
void forgetSlip() {}
void noteRehomeAfterSlip() {}
bool takeRehomeNotice() { return false; }
}  // namespace belt_tension_test
namespace drive_lab {
void start() { modeBegins(); }
void press() {}
void back() {}
}  // namespace drive_lab
namespace find_depth {
void start() { modeBegins(); }
void press() {}
void forget() {}
void leave() {}
bool leaving() { return false; }
bool takeDepthPercent(auto_depth::Target, float, float &) { return false; }
}  // namespace find_depth
namespace pressure_hold {
void start() { modeBegins(); }
void press() {}
void release() {}
void leave(bool) {}
void slack() {}
bool leaving() { return false; }
}  // namespace pressure_hold
namespace teach {
void start() { modeBegins(); }
void press() {}
void again() {}
void leave(bool) {}
bool leaving() { return false; }
bool takeTaughtWindow(int, float &, float &) { return false; }
}  // namespace teach
namespace driveGuard {
void setPlaying(bool) {}
}
namespace restartRest {
bool waitsForPress() { return false; }
void homed() {}
void modeStarts() { ++modeNotes; }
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
