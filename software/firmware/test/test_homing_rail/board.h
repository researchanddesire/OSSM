#pragma once

// Include this first: the simulated OSSM's (rail.h) stand-ins for headers that
// need the ESP32, its libraries or the whole state machine.

#define CONFIG_IDF_TARGET_ESP32 1  // the board that takes an OSSM HAT

#include <Arduino.h>

// Macros that the ESP32's Arduino.h doesn't have.
#undef abs
#undef round
#undef min
#undef max

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rail.h"

#define IRAM_ATTR

// ArduinoFake wants a mock for each of these and remembers every call.
inline uint32_t railMillis() { return static_cast<uint32_t>(rail::nowMs()); }
int railAnalogRead(int pin);
int railDigitalRead(int pin);
void railDigitalWrite(int pin, int level);
#define millis railMillis
#define analogRead railAnalogRead
#define digitalRead railDigitalRead
#define digitalWrite railDigitalWrite

// Set OSSM_RAIL_LOG=1 to see what the firmware logs.
void railLog(const char *format, ...);
#define ESP_LOGE(tag, ...) (railLog("E " tag ": "), railLog(__VA_ARGS__), railLog("\n"))
#define ESP_LOGW(tag, ...) (railLog("W " tag ": "), railLog(__VA_ARGS__), railLog("\n"))
struct RailSerial {
    template <class... Values>
    void printf(const char *format, Values... values) { railLog(format, values...); }
    void println(const char *text) { railLog("%s\n", text); }
};
inline RailSerial railSerial;
#define Serial railSerial

// services/stepper.h
#define SOFTWARE_STEPPER_H
#include "MotionAxis.h"
#include "constants/Pins.h"
enum class StepperFrame { Native, StrokeEngine };
extern MotionAxis *stepper;
extern StepperFrame stepperFrame;
void stepperTranslateFrame(StepperFrame to);

// services/led.h
#define OSSM_SOFTWARE_LED_H
inline void setHomingActive(bool, bool) {}
inline void setLEDStatusError() {}

// services/communication/mqtt.h
#define LOCKBOX_MQTT_H
inline void mqttPause() {}
inline void mqttResume() {}

// ossm/state/state.h
#define OSSM_STATE_STATE_H
#include "ossm/Events.h"
struct StateMachine {
    void process_event(const HomingPassDone &event);
    void process_event(const HomingFailed &event);
    void process_event(const MotorSafetyFault &event);
};
extern StateMachine *stateMachine;
