#pragma once

// The state machine's actions on a desk: what ossm/state/actions.cpp includes,
// without the pages, the motor and the radio it also reaches. A test includes
// this and then the firmware's own ble.cpp, settings.cpp and actions.cpp.

#include "services/motorSafety.h"  // before Arduino's abs()

#include <Arduino.h>

#define ESP_LOGI(tag, format, ...)

#include "constants/Menu.h"
#include "ossm/Events.h"

#define OSSM_HOMING_HOMING_H
#define OSSM_MENU_MENU_H
#define OSSM_PAGES_ERROR_H
#define OSSM_PAGES_PAIRING_H
#define OSSM_PAGES_HELLO_H
#define OSSM_PAGES_HELP_H
#define OSSM_PAGES_PREFLIGHT_H
#define OSSM_PAGES_UPDATE_H
#define OSSM_PAGES_WIFI_H
#define OSSM_STATE_GUARDS_H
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
void drawPairingFailed() {}
}  // namespace pages
namespace homing {
void startHoming() {}
void startSecondHoming(homing_session::Ticket) {}
bool hasTaskCreationFailed() { return false; }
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
bool available() { return false; }
void restart() {}
void rest() {}
}  // namespace forceLimit

Menu ossmGetMenuOption();
bool ossmPressedOnDevice() { return false; }
bool motorHomingTicketCurrent(MotorHomingTicket) { return true; }
bool completeMotorHomingSession(MotorHomingTicket) { return true; }
void cancelMotorHomingSession() {}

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

// services/communication/nimble.h
void resetSpeedForModeStart();
void noteMenuOpened();
