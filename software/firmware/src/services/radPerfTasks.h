#pragma once

#include <esp_task.h>
#include <freertos/FreeRTOS.h>

#include "radPerf.h"

// The OSSM's tasks for the Test Rig's stack report: the name FreeRTOS stores
// and the bytes requested at creation (0 when not known at compile time).
// Include from radHil.cpp only.
//
// FreeRTOS keeps 15 characters of a name, so a longer one is listed as stored.
// The rig reads some words anywhere on the console as a crash (see
// software/scripts/hil): a name may hold only letters, digits, space and
// . _ : - and none of those words.
//
// Keep each size the same expression its xTaskCreate call uses. A task that
// is not running when the report is taken is left out of that report.

static_assert(configMAX_TASK_NAME_LEN == 16, "The names below are cut at 15 characters");

namespace rad_perf_tasks {

#ifdef VERSIONDEV
constexpr uint32_t serialIdentity = 6656;  // consoleStackBytes, serialIdentity.cpp
#else
constexpr uint32_t serialIdentity = 3584;  // consoleStackBytes, serialIdentity.cpp
#endif

// OSSM_HAT_SERIAL_BACKEND (services/ossmHat.h) picks the HAT reader.
#if defined(CONFIG_IDF_TARGET_ESP32) && !defined(OSSM_ALT)
constexpr uint32_t hatReader = 4864;  // ossmHat.cpp
#else
constexpr uint32_t hatReader = 3072;  // readerStack, ossmHatAlt.cpp
#endif

#ifdef CONFIG_ARDUINO_LOOP_STACK_SIZE
constexpr uint32_t arduinoLoop = CONFIG_ARDUINO_LOOP_STACK_SIZE;
#else
constexpr uint32_t arduinoLoop = 8192;  // ARDUINO_LOOP_STACK_SIZE, Arduino core main.cpp
#endif

#ifdef CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE
constexpr uint32_t nimbleHost = CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE;  // platformio.ini
#else
constexpr uint32_t nimbleHost = 0;
#endif

#ifdef CONFIG_MQTT_TASK_STACK_SIZE
constexpr uint32_t mqtt = CONFIG_MQTT_TASK_STACK_SIZE;
#else
constexpr uint32_t mqtt = 6 * 1024;  // MQTT_TASK_STACK, esp-mqtt mqtt_config.h
#endif

}  // namespace rad_perf_tasks

inline constexpr RadPerfTask radPerfTasks[] = {
    // Running from boot.
    {"radHil", 5120},                                    // observerStack, radHil.cpp (RAD_HIL_BROKER_ONLY)
    {"serialIdentity", rad_perf_tasks::serialIdentity},  // serialIdentity.cpp
    {"buttonTask", 4 * configMINIMAL_STACK_SIZE},        // main.cpp
    {"headerBar", 4 * configMINIMAL_STACK_SIZE},         // components/HeaderBar.cpp
    {"nimbleLoop", 5 * configMINIMAL_STACK_SIZE},        // communication/nimble.cpp
    {"rad-ble-v1", 12288},       // radble::DEFAULT_TASK_STACK_BYTES; rad_ble.cpp asks for the default
    {"motorSafety", 4096},       // motorSafety.cpp
    {"motorSafetyRepo", 4096},   // "motorSafetyReport", motorSafety.cpp
    {"serialMotion", 4096},      // motorMotion.cpp, only once a HAT has taken over motion
    {"ossmHat", rad_perf_tasks::hatReader},
    {"StepperTask", 2000},       // STACK_SIZE, FastAccelStepper pd_esp32/esp32_queue.cpp (ESP-IDF 4)

    // One screen task at a time.
    {"drawHello", 3 * configMINIMAL_STACK_SIZE},        // pages/hello.cpp
    {"drawMenuTask", 4 * configMINIMAL_STACK_SIZE},     // menu/menu.cpp
    {"savedPatterns", 5 * configMINIMAL_STACK_SIZE},    // menu/menu.cpp
    {"drawPreflightTa", 3 * configMINIMAL_STACK_SIZE},  // "drawPreflightTask", pages/preflight.cpp
    {"drawPlayControl", 4 * configMINIMAL_STACK_SIZE},  // "drawPlayControlsTask", play_controls.cpp
    {"drawPatternCont", 3 * configMINIMAL_STACK_SIZE},  // "drawPatternControlsTask", pattern_controls.cpp
    {"blePairingPage", 3 * 1024},                       // pages/bluetooth.cpp
    {"bleForgetPage", 5 * 1024},                        // pages/bluetooth.cpp

    // Homing and the motion modes.
    {"startHomingTask", 4096},                           // homing/homing.cpp
    {"startSimplePene", 2048},                           // "startSimplePenetrationTask", simple_penetration.cpp
    {"startStrokeEngi", 2048},                           // "startStrokeEngineTask", stroke_engine.cpp
    {"publishStateTas", 5 * configMINIMAL_STACK_SIZE},   // "publishStateTask", stroke_engine.cpp
    {"Stroking", 2304},                                  // StrokeEngine::prepare(), running from boot
    {"startStreamingT", 5 * configMINIMAL_STACK_SIZE},   // "startStreamingTask", streaming/streaming.cpp
    {"drawnPlan", 4096},        // RawFramePlanner::stackBytes, streaming/drawn_frame_planner.h
    {"serialStopProbe", 6144},  // motorSafety.cpp
    {"serialTimerTest", 8192},  // motorSafety.cpp

    // Network and setup jobs that end by themselves.
    {"initNimbleTask", 8192},                            // commsStartStackBytes, main.cpp
    {"bootWait", 3328},                                  // bootWaitStackBytes, main.cpp
    {"mqttInit", 4 * configMINIMAL_STACK_SIZE},          // communication/mqtt.cpp
    {"mqttRestart", 4 * configMINIMAL_STACK_SIZE},       // communication/mqtt.cpp
    {"wifiRetry", 4 * configMINIMAL_STACK_SIZE},         // wm.cpp
    {"pairingTask", 12 * configMINIMAL_STACK_SIZE},      // OSSM_PAIRING_PAGE_STACK_BYTES, pages/pairing.cpp
    {"pairingStatusTa", 12 * configMINIMAL_STACK_SIZE},  // "pairingStatusTask", OSSM_PAIRING_STATUS_STACK_BYTES
    {"updateTask", 20 * configMINIMAL_STACK_SIZE},       // utils/update.cpp
    {"installTask", 20 * configMINIMAL_STACK_SIZE},      // utils/update.cpp
    {"wmProcessTask", 4 * configMINIMAL_STACK_SIZE},     // pages/wifi.cpp
    {"wifiConnect", 4 * configMINIMAL_STACK_SIZE},       // communication/wifi_join.hpp
    {"rad-net-ota", 2048},      // communication/rad_ble.cpp
    {"rad-restart", 4096},      // communication/rad_ble.cpp (2048 when RadBle.cpp starts it)
    {"rad-ble-restart", 2048},  // RadBle.cpp

    // ESP-IDF, Arduino and the radio stacks.
    {"loopTask", rad_perf_tasks::arduinoLoop},  // ends after setup()
    {"nimble_host", rad_perf_tasks::nimbleHost},
    {"btController", ESP_TASK_BT_CONTROLLER_STACK},
    {"mqtt_task", rad_perf_tasks::mqtt},
    {"wifi", 0},                // created inside the Wi-Fi library
    {"arduino_events", 4096},   // Arduino core WiFiGeneric.cpp
    {"sys_evt", ESP_TASKD_EVENT_STACK},
    {"tiT", ESP_TASK_TCPIP_STACK},
    {"esp_timer", ESP_TASK_TIMER_STACK},
    {"Tmr Svc", configTIMER_TASK_STACK_DEPTH},
    {"ipc0", CONFIG_ESP_IPC_TASK_STACK_SIZE},
    {"ipc1", CONFIG_ESP_IPC_TASK_STACK_SIZE},
    {"IDLE0", configIDLE_TASK_STACK_SIZE},
    {"IDLE1", configIDLE_TASK_STACK_SIZE},
};
