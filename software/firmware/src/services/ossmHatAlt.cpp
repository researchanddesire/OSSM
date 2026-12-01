#include "ossmHat.h"

#if !OSSM_HAT_CLASSIC_DRIVER

#include <Arduino.h>
#include <rom/ets_sys.h>
#include <soc/soc_caps.h>

#include <algorithm>
#include <atomic>

#include "AimFrame.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "hat_logic.h"
#include "ossmHatProtocol.hpp"
#include "services/ossmHatMode.h"
#include "services/stepper.h"
#include "services/motorMotion.h"
#include "services/tasks.h"

namespace ossm_hat {

namespace {

// 57AIM registers (YZ-AIM manual section V.2): 0x00 control mode (1 = STEP/DIR
// ignored) and 0x01 RS-485 output, then telemetry from telemetryStart.
constexpr uint16_t controlRegister = 0x00;
constexpr uint16_t controlCount = 2;
// FastAccelStepper takes the first pulse counters (ESP32: 8, ESP32-S3: 4).
constexpr uint8_t pulseCounterUnit = SOC_PCNT_UNITS_PER_GROUP - 1;
// Every read takes the full telemetry, which is back ~4.6 ms after the request
// at 115200 baud, so reads start every 5 ms on RTOS ticks: 200 a second. The
// servo also ignores a request that starts less than ~3.7 ms after the
// previous one (Test Rig).
static_assert(configTICK_RATE_HZ == 1000, "read slots are in 1 ms ticks");
constexpr TickType_t readSlot = 5;
constexpr uint32_t minSpacingUs = 3900;
// Consecutive failed reads (each waits a reply timeout) before the servo
// counts as gone. Counting failures, not time, ignores CPU stalls.
constexpr uint32_t maxFailures = 20;
constexpr uint32_t readerStack = 3072;
// One slot in this many reads the control mode instead of telemetry.
constexpr uint32_t controlEverySlots = controlPollMs / readSlot;

HardwareSerial &uart = Serial2;
bool present = false;
volatile bool answering = false;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Telemetry latest;
int32_t anchorCounts = 0;   // encoder count that pulse total 0 maps onto
int32_t samplePulses = 0;   // pulse total when `latest` was read
int32_t pulses = 0;         // STEP pulses since the counter was attached
int16_t lastCount = 0;
bool beginAttempted = false;
// For getOssmHatPresence() on other tasks: whether begin() has decided, and
// whether it looked for a HAT at all.
enum ProbeState : uint8_t { NotProbed, Skipped, Probed };
std::atomic<uint8_t> probeState{NotProbed};
std::atomic<uint32_t> foundBaud{0};
FastAccelStepper *pulseStepper = nullptr;
// The same readings in the form every board shares, for the interlock and
// the HAT diagnostics. Guarded by `lock`.
OssmHatTelemetry shared;
OssmHatControlSnapshot controls;
SampleRate sampleRate;

// ── One request on the bus at a time ────────────────────────────────────
uint8_t sent[8];
size_t sentLength = 0;
size_t replyLength = 0;
uint8_t rx[AimFrame::maxFrame + 8];
uint32_t replyTimeoutMs = 10;
uint32_t lastStartUs = 0;

void prepareRead(uint16_t address, uint16_t count) {
    sentLength = AimFrame::buildRead(sent, motorId, address, count);
    replyLength = AimFrame::replyLength(AimFrame::fcReadHolding, count);
}

// Send `sent` and block until its reply is in rx (true) or it timed out.
bool exchange() {
    const uint32_t since = micros() - lastStartUs;
    if (since < minSpacingUs) ets_delay_us(minSpacingUs - since);
    lastStartUs = micros();
    while (uart.available()) uart.read();
    uart.write(sent, sentLength);
    size_t received = 0;
    for (;;) {
        const auto reply =
            AimFrame::parseReply(rx, received, motorId, sent[1], replyLength);
        if (reply.status == AimFrame::Status::Ok) {
            if (reply.offset > 0) memmove(rx, rx + reply.offset, replyLength);
            return true;
        }
        const uint32_t waitedMs = (micros() - lastStartUs) / 1000;
        if (reply.status != AimFrame::Status::Incomplete ||
            waitedMs >= replyTimeoutMs || received >= sizeof(rx)) {
            return false;
        }
        // Sleeps until bytes land (a stray 0x00 before the reply costs a pass).
        uart.setTimeout(replyTimeoutMs - waitedMs);
        received += uart.readBytes(
            rx + received, std::max<size_t>(1, replyLength - std::min(received, replyLength)));
    }
}

// Extend the 16-bit hardware count into the running pulse total.
int32_t countPulses() {
    const int16_t count = pulseStepper->readPulseCounter();
    portENTER_CRITICAL(&lock);
    pulses = hat_logic::accumulatePulses(pulses, lastCount, count);
    const int32_t total = pulses;
    portEXIT_CRITICAL(&lock);
    lastCount = count;
    return total;
}

// Store the telemetry reply in rx, read while the pulse total was `atPulses`.
void storeReply(int32_t atPulses) {
    uint16_t r[telemetryCount];
    for (uint16_t i = 0; i < telemetryCount; i++) {
        r[i] = AimFrame::be16(rx + 3 + 2 * i);
    }
    const auto reading = hat_logic::decodeTelemetry(r);
    // ENA is active low (services/stepper.cpp). While the servo is off it
    // ignores pulses, so it comes back on holding wherever it now is: map
    // that spot onto the pulse total until it does.
    const bool outputOff = digitalRead(Pins::Driver::motorEnablePin) == HIGH;
    const uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    static_cast<hat_logic::ServoReading &>(latest) = reading;
    latest.sampledMs = now;
    samplePulses = atPulses;
    if (outputOff) {
        anchorCounts = hat_logic::anchorAt(reading.positionCounts, atPulses,
                                           Config::Hat::countsPerPulse);
    }
    // A gap longer than freshness starts a new continuity, as on the classic
    // board, so a reference cannot outlive a lost servo.
    if (!fresh(shared, now) && ++shared.continuity == 0) ++shared.continuity;
    shared.positionCounts = reading.positionCounts;
    shared.currentAmps = reading.currentAmps;
    shared.voltageVolts = reading.voltage;
    shared.speedRpm = reading.speedRpm;
    shared.temperatureC = reading.temperatureC;
    shared.outputPercent = reading.outputPercent;
    shared.alarm = reading.alarm;
    shared.updatedAtMs = now;
    if (++shared.sequence == 0) ++shared.sequence;
    sampleRate.accepted(now);
    portEXIT_CRITICAL(&lock);
}

bool readControls() {
    prepareRead(controlRegister, controlCount);
    if (!exchange()) return false;
    const uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    controls.valid = true;
    controls.modbusEnable = AimFrame::be16(rx + 3);
    controls.outputEnable = AimFrame::be16(rx + 5);
    controls.updatedAtMs = now;
    controls.continuity = shared.continuity;
    portEXIT_CRITICAL(&lock);
    return true;
}

// One read, paired with the pulse total halfway through it (about when the
// servo samples its encoder). Needs the pulse counter attached.
bool read() {
    prepareRead(telemetryStart, telemetryCount);
    const int32_t before = countPulses();
    if (!exchange()) return false;
    const int32_t after = countPulses();
    storeReply(before + (after - before) / 2);
    return true;
}

bool openAt(uint32_t baud) {
    uart.end();
    uart.setRxBufferSize(256);
    uart.begin(baud, SERIAL_8N1, Pins::Hat::rx, Pins::Hat::tx);
    // The UART drives DE from its RTS pin: no software direction switching.
    replyTimeoutMs = baud >= 57600 ? 10 : 50;
    return uart.setPins(Pins::Hat::rx, Pins::Hat::tx, -1, Pins::Hat::de) &&
           uart.setMode(UART_MODE_RS485_HALF_DUPLEX);
}

// ── Reader task: one read per slot, only when a HAT answered ────────────
void readLoop(void *) {
    TickType_t wake = xTaskGetTickCount();
    uint32_t failures = 0;
    uint32_t slot = 0;
    for (;;) {
        if (++slot % controlEverySlots == 0 ? readControls() : read()) {
            failures = 0;
        } else if (++failures >= maxFailures) {
            // Motion never depended on the HAT: only the readings go.
            answering = false;
            ESP_LOGE("HAT", "Servo stopped answering on RS-485; using board readings");
            vTaskDelete(nullptr);
        }
        // Next slot; after a timeout start afresh rather than catch up.
        wake += readSlot;
        const TickType_t now = xTaskGetTickCount();
        if (static_cast<int32_t>(wake - now) <= 0) wake = now + 1;
        vTaskDelay(wake - now);
    }
}

}  // namespace

bool begin() {
    if (beginAttempted) return present;
    beginAttempted = true;
#if defined(OSSM_HAT_DISABLED) || defined(AJ_DEVELOPMENT_HARDWARE)
    // Build without HAT support (or a board that uses IO22 for its display).
    probeState.store(Skipped);
    return false;
#else
    if (ossmHatOff()) {
        // Serial `hat off`: no probe is sent and the transceiver's driver
        // stays off; motion and homing use the board alone.
        digitalWrite(Pins::Hat::de, LOW);
        pinMode(Pins::Hat::de, OUTPUT);
        ESP_LOGW("HAT", "HAT off (serial setting): RS-485 unused; send hat auto to restore");
        probeState.store(Skipped);
        return false;
    }
    pulseStepper = getMotorPulseStepper();
    if (pulseStepper == nullptr) {
        probeState.store(Probed);
        return false;
    }
    // A motor powered up with the board may need a moment before it answers.
    prepareRead(telemetryStart, telemetryCount);
    for (int attempt = 0; attempt < 3 && !present; attempt++) {
        for (uint32_t baud : {115200u, 19200u}) {
            if (openAt(baud) && exchange()) {
                present = true;
                foundBaud.store(baud);
                ESP_LOGI("HAT", "OSSM HAT found at %u baud", baud);
                break;
            }
        }
    }
    // The pulse counter must attach in the native frame (initStepper).
    if (present && !pulseStepper->attachToPulseCounter(pulseCounterUnit, 0, 0)) {
        ESP_LOGE("HAT", "OSSM HAT answered but no pulse counter is free");
        present = false;
    }
    probeState.store(Probed);
    if (!present) {
        uart.end();
        ESP_LOGI("HAT", "No OSSM HAT: STEP/DIR only");
        return false;
    }
    lastCount = pulseStepper->readPulseCounter();
    read();  // anchor the encoder at boot, before any motion
    // The firmware never writes to the servo. One left in RS-485 control
    // (a power cycle clears it) would not follow the pulses: the interlock
    // refuses to enable it.
    if (readControls() && controls.modbusEnable != 0) {
        ESP_LOGE("HAT", "Servo is in RS-485 control and ignores STEP/DIR; "
                        "power-cycle the motor");
    }
    portENTER_CRITICAL(&lock);
    anchorCounts = hat_logic::anchorAt(latest.positionCounts, samplePulses,
                                       Config::Hat::countsPerPulse);
    portEXIT_CRITICAL(&lock);
    // Beside the motion tasks, at their priority: position matters as much.
    // The reader mostly sleeps on the UART. Its stack is allocated here, so
    // boards without a HAT pay nothing.
    answering = xTaskCreatePinnedToCore(readLoop, "ossmHat", readerStack,
                                        nullptr, configMAX_PRIORITIES - 1,
                                        nullptr, Tasks::operationTaskCore) ==
                pdPASS;
    if (!answering) ESP_LOGE("HAT", "Could not start the OSSM HAT reader");
    return true;
#endif
}

bool isPresent() { return present; }

bool isAnswering() { return answering; }

Telemetry telemetry() {
    portENTER_CRITICAL(&lock);
    const Telemetry copy = latest;
    portEXIT_CRITICAL(&lock);
    return copy;
}

int32_t followingErrorPulses() {
    portENTER_CRITICAL(&lock);
    const int32_t error = hat_logic::followingErrorPulses(
        latest.positionCounts, anchorCounts, samplePulses,
        Config::Hat::countsPerPulse);
    portEXIT_CRITICAL(&lock);
    return error;
}

}  // namespace ossm_hat

// The common HAT view. Detection here is the boot-time answer; readings go
// stale, as on the classic board, if the servo later stops answering.
void initOssmHat() { ossm_hat::begin(); }
bool ossmHatDetected() { return ossm_hat::isPresent(); }

ossm_hat_presence::Report getOssmHatPresence() {
    using namespace ossm_hat_presence;
    const uint8_t state = ossm_hat::probeState.load();
    Report report;
    report.presence = classify(state == ossm_hat::Skipped || ossmHatOff(),
                               state == ossm_hat::Probed, state == ossm_hat::Probed && ossm_hat::present);
    if (report.presence == Presence::Installed) {
        // The ALT HAT only reads the drive; motion stays on STEP/DIR.
        report.bus = Bus::StepDir;
        report.baudRate = ossm_hat::foundBaud.load();
    }
    return report;
}

OssmHatStatus getOssmHatStatus() {
    using namespace ossm_hat;
    OssmHatStatus status;
    status.detected = present;
    status.discoveryComplete = beginAttempted;
    status.baudRate = present ? uart.baudRate() : 0;
    const uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    const auto sample = shared;
    sampleRate.read(now, status.sampleRateHz, status.sampleWindowMs, status.sampleCount);
    portEXIT_CRITICAL(&lock);
    status.fresh = fresh(sample, now);
    status.ageMs = sample.sequence ? now - sample.updatedAtMs : UINT32_MAX;
    status.startupReady = status.fresh && status.sampleRateHz >= 30 && status.sampleWindowMs >= 500;
    return status;
}

bool readOssmHatTelemetry(OssmHatTelemetry &out) {
    portENTER_CRITICAL(&ossm_hat::lock);
    out = ossm_hat::shared;
    portEXIT_CRITICAL(&ossm_hat::lock);
    return ossm_hat::fresh(out, millis());
}

bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out) {
    portENTER_CRITICAL(&ossm_hat::lock);
    out = ossm_hat::controls;
    const auto sample = ossm_hat::shared;
    portEXIT_CRITICAL(&ossm_hat::lock);
    out.valid = ossm_hat::controlsFresh(out, sample, millis());
    return out.valid;
}

step_dir_interlock::Observation getOssmHatInterlockObservation() {
    OssmHatStatus status;
    status.detected = ossm_hat::present;
    portENTER_CRITICAL(&ossm_hat::lock);
    const auto sample = ossm_hat::shared;
    const auto controls = ossm_hat::controls;
    portEXIT_CRITICAL(&ossm_hat::lock);
    return ossm_hat::interlockObservation(status, sample, controls, millis());
}

bool ossmHatOwnsPin(int pin) {
    return ossm_hat::isPresent() &&
           (pin == Pins::Hat::de || pin == Pins::Hat::tx || pin == Pins::Hat::rx);
}

#endif  // !OSSM_HAT_CLASSIC_DRIVER
