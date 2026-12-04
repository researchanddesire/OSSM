#include "ossmHat.h"

#if OSSM_HAT_CLASSIC_DRIVER

#include <Arduino.h>
#include <atomic>
#include <driver/gpio.h>
#include <driver/uart.h>
#include <esp_log.h>

#include "constants/Pins.h"
#include "feedbackTiming.h"
#include "tasks.h"
#include "ossmHatMode.h"
#include "ossmHatProtocol.hpp"
#include "uart_drain.h"

namespace {

constexpr const char *tag = "OSSM_HAT";
constexpr uint32_t bauds[] = {115200, 19200, 9600, 38400};
constexpr size_t baudCount = sizeof(bauds) / sizeof(bauds[0]);
constexpr uint32_t listenSlotMs = 700;
constexpr uint32_t quietBeforeProbeMs = 1000;
constexpr uint32_t probeSlotMs = 1500;
// Request starts stay well above the drive's ~3.8 ms minimum gap.
constexpr uint32_t pollIntervalMs = 20;
constexpr uint32_t reconnectAfterMs = 2000;

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
// A stalled reader must not prevent the safety task from recording its last
// progress. These counters are diagnostic only and do not authorize motion.
std::atomic<uint32_t> rxPollAt{0}, rxByteAt{0}, rxPublishAt{0};
std::atomic<uint32_t> rxBytesSinceSample{0}, rxCrcSinceSample{0};
OssmHatStatus publishedStatus;
OssmHatTelemetry publishedSample;
OssmHatControlSnapshot publishedControls;
OssmHatDriveConfig publishedDriveConfig;
bool initialized = false;
// `hat off` keeps TX/RX/DE away from the expansion-pin users (BLE GPIO writes
// could otherwise raise DE) while the transmitter stays off.
bool reservedWhileOff = false;
// Initialization returned without looking for a HAT (off, disabled build or
// a conflicting display pinout). Written and read under stateMux.
bool lookupSkipped = false;

bool startUart(uint32_t baud) {
    Serial2.end();
    pinMode(Pins::Hat::direction, OUTPUT);
    digitalWrite(Pins::Hat::direction, LOW);
    Serial2.setRxBufferSize(512);
    Serial2.begin(baud, SERIAL_8N1, Pins::Hat::rx, Pins::Hat::tx);
    // Deliver bytes during long 9600-baud replies as well as at RX idle;
    // otherwise a whole slow reply could arrive after the resync timeout.
    Serial2.setRxFIFOFull(1);
    Serial2.setRxTimeout(2);
    // Establish inactive RTS before attaching the physical DE pad.
    const bool mode = Serial2.setMode(UART_MODE_RS485_HALF_DUPLEX);
    const bool pins = Serial2.setPins(Pins::Hat::rx, Pins::Hat::tx, -1,
                                      Pins::Hat::direction);
    gpio_pullup_en(static_cast<gpio_num_t>(Pins::Hat::rx));
    if (!pins || !mode) {
        Serial2.end();
        digitalWrite(Pins::Hat::direction, LOW);
        ESP_LOGE(tag, "UART2 RS485 setup failed");
        return false;
    }
    return true;
}

void reader(void *) {
    using feedback_timing::ReaderPoint;
    using feedback_timing::Stage;
    feedbackTimingReaderStarted();
    OssmHatDriveConfig driveConfig;
    ossm_hat::Decoder decoder(&driveConfig);
    ossm_hat::SampleRate sampleRate;
    OssmHatStatus status;
#ifdef OSSM_HAT_LISTEN_ONLY
    // Required on a shared safety bus: RTU has no multi-master arbitration.
    // This mode cannot transmit, even before the PC's first request is heard.
    status.passive = true;
#endif
    size_t baudIndex = 0;
    bool listeningSweep = true;
    bool lockedBaud = false;
    bool attempted = false;
    bool awaiting = false;
    uint32_t slotAt = millis();
    uint32_t lastByteAt = slotAt;
    uint32_t lastRxStamp = 0, bytesSinceSample = 0, crcAtSample = 0;
    uint32_t lastFrameAt = slotAt;
    uint32_t lastPollAt = slotAt;
    uint32_t lastControlPollAt = 0;
    bool controlsPolled = false;
    uint32_t requestAt = slotAt;
    status.baudRate = bauds[baudIndex];
    bool uartReady = startUart(status.baudRate);
    uint32_t publishedSequence = 0;

    auto advanceBaud = [&]() {
        baudIndex = (baudIndex + 1) % baudCount;
        if (baudIndex == 0) {
            if (listeningSweep) {
                listeningSweep = false;
                if (status.passive) status.discoveryComplete = true;
            } else {
                status.discoveryComplete = true;
                listeningSweep = true;
            }
        }
        status.baudRate = bauds[baudIndex];
        decoder.reset();
        uartReady = startUart(status.baudRate);
        slotAt = millis();
        lastByteAt = slotAt;
        awaiting = false;
        attempted = false;
        controlsPolled = false;
    };

    ESP_LOGI(tag, "Discovering AIM telemetry on TX=%d RX=%d DE=%d%s",
             Pins::Hat::tx, Pins::Hat::rx, Pins::Hat::direction,
             status.passive ? " (receive only)" : "");

    auto publishDecoder = [&]() {
        const uint32_t at = millis();
        status.fresh = ossm_hat::fresh(decoder.sample(), at);
        status.ageMs = decoder.sample().sequence ? at - decoder.sample().updatedAtMs : UINT32_MAX;
        status.validFrames = decoder.validFrames();
        status.crcErrors = decoder.crcErrors();
        sampleRate.read(at, status.sampleRateHz, status.sampleWindowMs, status.sampleCount);
        status.startupReady = status.fresh && status.sampleRateHz >= 30 && status.sampleWindowMs >= 500;
        portENTER_CRITICAL(&stateMux);
        publishedSample = decoder.sample();
        publishedControls = decoder.controls();
        publishedStatus = status;
        if (driveConfig.continuity != publishedDriveConfig.continuity ||
            driveConfig.observedAtMs != publishedDriveConfig.observedAtMs) {
            publishedDriveConfig = driveConfig;
        }
        portEXIT_CRITICAL(&stateMux);
        if (decoder.sample().sequence != publishedSequence) {
            publishedSequence = decoder.sample().sequence;
            if (publishedSequence != 0) feedbackTimingMark(Stage::Published, at);
        }
        rxBytesSinceSample.store(bytesSinceSample, std::memory_order_relaxed);
        rxCrcSinceSample.store(decoder.crcErrors() - crcAtSample, std::memory_order_relaxed);
        rxPublishAt.store(at, std::memory_order_relaxed);
    };

    for (;;) {
        const uint32_t loopAt = millis();
        feedbackTimingMark(Stage::ReaderLoop, loopAt);
        rxPollAt.store(loopAt, std::memory_order_relaxed);
        uint32_t now = loopAt;

        feedbackTimingPoint(ReaderPoint::Reading);
        // A truncated/noisy frame cannot poison the next transaction forever.
        // The AIM's normal request/reply turnaround is far below 20 ms.
        if (static_cast<uint32_t>(now - lastByteAt) > 20 &&
            !awaiting && Serial2.available()) {
            decoder.reset();
        }
        // Whole chunks, never one byte per call: with the driver's ring full,
        // each read call can wait a tick (see uart_drain.h). One bounded pass.
        // Each byte still reaches the same parser in order.
        uint8_t received[uart_drain::kChunkBytes];
        auto consume = [&](const uint8_t *chunk, size_t count) {
            now = millis();
            lastByteAt = now;
            for (size_t i = 0; i < count; ++i) {
                const uint8_t events = decoder.push(chunk[i], now);
                ++bytesSinceSample;
                if (events & ossm_hat::Decoder::Telemetry) {
                    bytesSinceSample = 0;
                    crcAtSample = decoder.crcErrors();
                }
                if (events & ossm_hat::Decoder::ExternalRequest) {
                    feedbackTimingMark(Stage::RequestSeen, now);
                    if (!status.passive) {
                        ESP_LOGI(tag, "External RS485 master detected; receive only until reboot");
                    }
                    status.passive = true;
                    lockedBaud = true;
                    lastFrameAt = now;
                }
                if (events & ossm_hat::Decoder::Telemetry) {
                    feedbackTimingMark(Stage::FrameAccepted, now);
                    if (!status.detected) {
                        ESP_LOGI(tag, "HAT AIM telemetry detected at %lu baud (%s)",
                                 static_cast<unsigned long>(status.baudRate),
                                 status.passive ? "passive" : "polled");
                    }
                    status.detected = true;
                    status.discoveryComplete = true;
                    lockedBaud = true;
                    lastFrameAt = now;
                    awaiting = false;
                    sampleRate.accepted(now);
                }
            }
            // At most once per millisecond, including inside a long drain.
            if (now != lastRxStamp) {
                lastRxStamp = now;
                rxByteAt.store(now, std::memory_order_relaxed);
                rxBytesSinceSample.store(bytesSinceSample, std::memory_order_relaxed);
                rxCrcSinceSample.store(decoder.crcErrors() - crcAtSample, std::memory_order_relaxed);
            }
        };
        const size_t drained = !uartReady ? 0 : uart_drain::pass(
            [] { return Serial2.available(); },
            [](uint8_t *buffer, size_t capacity) { return Serial2.read(buffer, capacity); },
            consume, received);
        if (drained != 0) {
            feedbackTimingMark(Stage::UartBytes, lastByteAt);
            feedbackTimingDrained(drained);
        }

        feedbackTimingPoint(ReaderPoint::Reconnecting);
        now = millis();
        if (awaiting && static_cast<uint32_t>(now - requestAt) >=
                            ossm_hat::replyTimeoutMs) {
            awaiting = false;
            decoder.reset();
        }

        if (lockedBaud && static_cast<uint32_t>(now - lastFrameAt) >= reconnectAfterMs) {
            // Keep a detected HAT latched across disconnects. Consumers see
            // stale telemetry, while the background reader searches again.
            lockedBaud = false;
            listeningSweep = true;
            baudIndex = baudCount - 1;
            advanceBaud();
        } else if (!lockedBaud) {
            const uint32_t slotAge = now - slotAt;
            if ((listeningSweep || status.passive) && slotAge >= listenSlotMs) {
                advanceBaud();
            } else if (!listeningSweep && !status.passive) {
                if (slotAge >= probeSlotMs ||
                    (attempted && !awaiting)) {
                    advanceBaud();
                }
            }
        }

        feedbackTimingPoint(ReaderPoint::Polling);
        now = millis();
        // Read-only standalone polling is allowed only after a complete
        // receive-only baud sweep and a long quiet bus. Once any external
        // master is observed this branch is permanently unavailable.
        const bool standalonePoll = uartReady && !status.passive &&
            !listeningSweep && !awaiting &&
            (lockedBaud || !attempted) &&
            static_cast<uint32_t>(now - lastPollAt) >= pollIntervalMs &&
            static_cast<uint32_t>(now - lastByteAt) >=
                (lockedBaud ? 3U : quietBeforeProbeMs);
        if (standalonePoll) {
            uint8_t request[8];
            // The full block from register 0 carries the control mode and the
            // whole telemetry block in one coherent reply.
            const bool includeControls =
                ossm_hat::controlPollDue(controlsPolled, now, lastControlPollAt);
            const uint16_t firstRegister = includeControls ? 0 : ossm_hat::telemetryStart;
            const uint16_t registerCount = includeControls ? 26 : ossm_hat::telemetryCount;
            const size_t length = AimFrame::buildRead(
                request, ossm_hat::motorId, firstRegister, registerCount);
            decoder.reset();
            decoder.expectRead(ossm_hat::motorId, firstRegister, registerCount, now);
            if (includeControls) {
                controlsPolled = true;
                lastControlPollAt = now;
            }
            awaiting = true;
            attempted = true;
            requestAt = now;
            lastPollAt = now;
            Serial2.write(request, length);
            Serial2.flush();
            // As bus master the request is this reader's own.
            feedbackTimingMark(Stage::RequestSeen, millis());
        }

        feedbackTimingPoint(ReaderPoint::Publishing);
        publishDecoder();
        feedbackTimingPoint(ReaderPoint::Sleeping);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

}  // namespace

void initOssmHat() {
    if (initialized) return;
#ifdef OSSM_HAT_DISABLED
    portENTER_CRITICAL(&stateMux);
    publishedStatus.discoveryComplete = true;
    lookupSkipped = true;
    portEXIT_CRITICAL(&stateMux);
    return;
#endif
    if (ossmHatOff()) {
        // Serial `hat off`, as OSSM_HAT_DISABLED: no reader task, so nothing
        // is ever sent on the RS-485 bus; discovery completes with nothing
        // detected and the board moves and homes on its own sensors.
        digitalWrite(Pins::Hat::direction, LOW);
        pinMode(Pins::Hat::direction, OUTPUT);
        reservedWhileOff = true;
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        lookupSkipped = true;
        portEXIT_CRITICAL(&stateMux);
        ESP_LOGW(tag, "HAT off (serial setting): RS485 unused; send hat auto to restore");
        return;
    }
    if (Pins::Hat::tx == Pins::Remote::displayClock ||
        Pins::Hat::rx == Pins::Remote::displayClock) {
        ESP_LOGW(tag, "HAT UART conflicts with this development display pinout");
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        lookupSkipped = true;
        portEXIT_CRITICAL(&stateMux);
        return;
    }
    // Hold the transmitter off from the first initialization instruction.
    pinMode(Pins::Hat::direction, OUTPUT);
    digitalWrite(Pins::Hat::direction, LOW);
    initialized = true;
    if (xTaskCreatePinnedToCore(reader, "ossmHat", 4096, nullptr,
                              Tasks::hatReaderPriority, nullptr, Tasks::stepperCore) != pdPASS) {
        ESP_LOGE(tag, "Cannot create HAT reader task");
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        portEXIT_CRITICAL(&stateMux);
    }
}

bool ossmHatDetected() {
    portENTER_CRITICAL(&stateMux);
    const bool detected = publishedStatus.detected;
    portEXIT_CRITICAL(&stateMux);
    return detected;
}

ossm_hat_presence::Report getOssmHatPresence() {
    using namespace ossm_hat_presence;
    portENTER_CRITICAL(&stateMux);
    const bool skipped = lookupSkipped;
    const bool checked = publishedStatus.discoveryComplete;
    const bool detected = publishedStatus.detected;
    const bool passive = publishedStatus.passive;
    const uint32_t baudRate = publishedStatus.baudRate;
    portEXIT_CRITICAL(&stateMux);
    Report report;
    report.presence = classify(skipped || ossmHatOff(), checked, detected);
    if (report.presence == Presence::Installed) {
        // Motion is always STEP/DIR and the HAT only reads the drive. A drive
        // left in RS-485 control is refused by the STEP/DIR interlock.
        report.bus = passive ? Bus::ReceiveOnly : Bus::StepDir;
        report.baudRate = baudRate;
    }
    return report;
}

step_dir_interlock::Observation getOssmHatInterlockObservation() {
    portENTER_CRITICAL(&stateMux);
    const auto status = publishedStatus;
    const auto sample = publishedSample;
    const auto controls = publishedControls;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::interlockObservation(status, sample, controls, millis());
}

bool readOssmHatTelemetry(OssmHatTelemetry &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::fresh(out, millis());
}

OssmHatRxProgress getOssmHatRxProgress() {
    return {rxPollAt.load(std::memory_order_relaxed), rxByteAt.load(std::memory_order_relaxed),
            rxPublishAt.load(std::memory_order_relaxed), rxBytesSinceSample.load(std::memory_order_relaxed),
            rxCrcSinceSample.load(std::memory_order_relaxed)};
}

OssmHatStatus getOssmHatStatus() {
    portENTER_CRITICAL(&stateMux);
    OssmHatStatus status = publishedStatus;
    const OssmHatTelemetry sample = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    status.fresh = ossm_hat::fresh(sample, millis());
    status.ageMs = sample.sequence
                       ? static_cast<uint32_t>(millis() - sample.updatedAtMs)
                       : UINT32_MAX;
    status.startupReady = status.fresh && status.sampleRateHz >= 30.0f &&
                          status.sampleWindowMs >= 500;
    return status;
}

bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedControls;
    const OssmHatTelemetry sample = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    out.valid = ossm_hat::controlsFresh(out, sample, now);
    return out.valid;
}

bool readOssmHatDriveConfig(OssmHatDriveConfig &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedDriveConfig;
    const auto sample = publishedSample;
    const auto controls = publishedControls;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::controlsFresh(controls, sample, millis()) &&
           out.continuity == controls.continuity && out.observedAtMs == controls.updatedAtMs;
}

bool ossmHatOwnsPin(int pin) {
    return (initialized || reservedWhileOff) &&
           (pin == Pins::Hat::tx || pin == Pins::Hat::rx || pin == Pins::Hat::direction);
}

#endif  // OSSM_HAT_CLASSIC_DRIVER
