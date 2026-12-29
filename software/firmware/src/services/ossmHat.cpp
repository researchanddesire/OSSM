#include "ossmHat.h"

#if OSSM_HAT_SERIAL_BACKEND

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
#include "drive_cap_logic.h"
#include "fast_code.h"
#include "hat_discovery_logic.h"
#include <Preferences.h>

namespace {

constexpr const char *tag = "OSSM_HAT";
constexpr uint32_t bauds[] = {115200, 19200, 9600, 38400};
constexpr size_t baudCount = sizeof(bauds) / sizeof(bauds[0]);
constexpr uint32_t listenSlotMs = 700;
constexpr uint32_t quietBeforeProbeMs = 1000;
constexpr uint32_t probeSlotMs = 1500;
constexpr uint32_t pollIntervalMs = 20;
constexpr uint32_t reconnectAfterMs = 2000;
// The AIM answers a register write within a few milliseconds. A write that
// waited as long as a telemetry read would cost four readings.
constexpr uint32_t writeReplyTimeoutMs = 40;

portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;
// A stalled reader must not prevent the safety task from recording its last
// progress. These counters are diagnostic only and do not authorize motion.
std::atomic<uint32_t> rxPollAt{0}, rxByteAt{0}, rxPublishAt{0};
std::atomic<uint32_t> rxBytesSinceSample{0}, rxCrcSinceSample{0};
OssmHatStatus publishedStatus;
OssmHatTelemetry publishedSample;
OssmHatControlSnapshot publishedControls;
OssmHatDriveConfig publishedDriveConfig;
std::atomic<bool> driveConfigReadAsked{false};
std::atomic<bool> followingErrorWanted{false};
// Development register scan: one read asked for (under stateMux), and its
// answer.
bool registerReadAsked = false;
uint16_t registerReadStart = 0, registerReadCount = 0;
uint32_t registerReadSerial = 0;
OssmHatRegisterRead publishedRegisterRead;
// The board remembers a HAT from the time when it moved its servo over RS-485
// (read once, before the reader starts).
bool hatExpectedAtBoot = false;
bool initialized = false;
// `hat off` keeps TX/RX/DE away from the expansion-pin users (BLE GPIO writes
// could otherwise raise DE) while the transmitter stays off.
bool reservedWhileOff = false;
// Initialization returned without looking for a HAT (off, disabled build or
// a conflicting display pinout). Written and read under stateMux.
bool lookupSkipped = false;
// The Force Limit's output cap. Any task leaves a request under stateMux;
// only the reader sends it, between two telemetry reads.
uint16_t capWanted = 0;
bool capUrgent = false;
// Write the wanted cap once more even though the drive holds it
// (requestOssmHatOutputCapRewrite).
bool capRewrite = false;
OssmHatOutputCap publishedCap;
// Drive tuning (drive_tuning_logic.h). Requests and results under stateMux;
// only the reader sends, one register write between two telemetry reads.
OssmHatTuning tuningState;
// Bumped by every request, so a result is only recorded against the request
// it was sent for.
uint32_t tuningRequestSerial[drive_tuning::registerCount] = {};
// Reader only: the servo's echo of the register write that was sent last.
drive_cap::LateEcho ownEcho;

struct RegisterWrite {
    // The servo took the value.
    bool confirmed = false;
    // It answered, and holds `value`: what was sent, or its own where it did
    // not take that.
    bool answered = false;
    uint16_t value = 0;
    // Another master uses the bus. From then on this board only listens.
    bool otherMaster = false;
};

// Reader only, through writeRegister(): one register write (FC06) and the
// servo's answer. The bus must first have been quiet for 3 ms.
RegisterWrite exchangeWrite(uint16_t reg, uint16_t value, ossm_hat::Decoder &decoder) {
    RegisterWrite result;
    uint8_t chunk[uart_drain::kChunkBytes];
    // Every byte goes through the bus parser, so that a request of another
    // master is noticed here too, also one that began before this exchange.
    auto drain = [&]() {
        return uart_drain::pass(
            [] { return Serial2.available(); },
            [](uint8_t *buffer, size_t capacity) { return Serial2.read(buffer, capacity); },
            [&](const uint8_t *bytes, size_t count) {
                const uint32_t at = millis();
                for (size_t i = 0; i < count; ++i) {
                    const bool own = ownEcho.push(bytes[i], at, AimFrame::crc16);
                    if (own) {
                        result.answered = true;
                        result.value = ownEcho.value();
                    }
                    if ((decoder.push(bytes[i], at) & ossm_hat::Decoder::ExternalRequest) && !own)
                        result.otherMaster = true;
                }
            }, chunk);
    };

    uint32_t quietAt = micros();
    const uint32_t startedAt = millis();
    while (static_cast<uint32_t>(micros() - quietAt) < 3000) {
        if (drain() != 0) quietAt = micros();
        if (result.otherMaster || static_cast<uint32_t>(millis() - startedAt) >= 50) return result;
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    uint8_t request[8];
    const size_t length = AimFrame::buildWriteSingle(request, ossm_hat::motorId, reg, value);
    // What came in until now answered an earlier write. From here on the echo
    // of this one is expected, also after this exchange has given up on it.
    result = {};
    ownEcho.expect(request, millis());
    Serial2.write(request, length);
    Serial2.flush();
    const uint32_t sentAt = millis();
    for (bool last = false; !result.answered && !result.otherMaster && !last;) {
        // The time is looked at first: what arrived while this task had to
        // wait for its turn still counts.
        last = static_cast<uint32_t>(millis() - sentAt) >= writeReplyTimeoutMs;
        drain();
        if (!result.answered && !last) vTaskDelay(pdMS_TO_TICKS(1));
    }
    result.confirmed = result.answered && result.value == value;
    // Another value may be the late answer to an earlier write.
    if (result.answered && !result.confirmed) ownEcho.expect(request, millis());
    return result;
}

// Reader only: UART2 holds the RS-485 setup below (driver, pins, mode and
// receive thresholds), so a change of bit rate needs nothing else.
bool uartConfigured = false;

bool startUart(uint32_t baud) {
    if (uartConfigured) {
        // The search for a HAT only changes the bit rate. Deleting and
        // installing the driver for every rate freed and allocated its
        // object, ring buffer and locks about once a second for as long as
        // no HAT answered, which split the free internal RAM around them.
        Serial2.updateBaudRate(baud);
        // Nothing is being sent (every exchange ends with a flush); drop what
        // was received at the previous rate, as a new driver did.
        Serial2.flush(false);
        return true;
    }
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
    uartConfigured = true;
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
    bool awaitingControls = false;  // the outstanding poll is the full read
    bool awaitingScan = false;      // ...or a development register scan read
    uint32_t lastScanAt = 0;
    auto finishScan = [&](OssmHatRegisterRead::Outcome outcome, const ossm_hat::Decoder *from) {
        portENTER_CRITICAL(&stateMux);
        publishedRegisterRead.outcome = outcome;
        publishedRegisterRead.atMs = millis();
        if (from != nullptr) {
            publishedRegisterRead.exception = from->capturedException();
            const uint16_t count = from->capturedCount();
            for (uint16_t i = 0; i < count && i < 16; ++i) publishedRegisterRead.words[i] = from->capturedWord(i);
        }
        portEXIT_CRITICAL(&stateMux);
    };
    // How long the pending read may wait for its reply.
    uint32_t replyWaitMs = ossm_hat::replyTimeoutMs;
    uint32_t slotAt = millis();
    uint32_t lastByteAt = slotAt;
    uint32_t lastRxStamp = 0, bytesSinceSample = 0, crcAtSample = 0;
    uint32_t lastFrameAt = slotAt;
    uint32_t lastPollAt = slotAt;
    uint32_t lastControlPollAt = 0;
    bool controlsPolled = false;
    bool controlsSeen = false;  // status.stepDirDrive is the drive's own word
    uint32_t requestAt = slotAt;
    status.baudRate = bauds[baudIndex];
    bool uartReady = startUart(status.baudRate);
    // The search at start-up: quick on a silent bus (hat_discovery_logic.h).
    hat_discovery::BootSearch bootSearch(hatExpectedAtBoot);
    const uint32_t searchStartedAt = slotAt;

    auto advanceBaud = [&]() {
        baudIndex = (baudIndex + 1) % baudCount;
        if (baudIndex == 0) {
            if (listeningSweep) {
                listeningSweep = false;
                bootSearch.listeningDone();
                if (status.passive) status.discoveryComplete = true;
            } else if (!bootSearch.sweepEndsSearch(millis() - searchStartedAt)) {
                // A servo powered up with the board may not answer yet:
                // probe every baud rate again.
            } else {
                if (!status.discoveryComplete)
                    ESP_LOGW(tag, "No HAT found %lu ms into the search%s",
                             static_cast<unsigned long>(millis() - searchStartedAt),
                             bootSearch.quick() ? " (silent bus)" : "");
                status.discoveryComplete = true;
                bootSearch.finished();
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

    uint32_t publishedSequence = 0;
    // Output cap (register 0x18): the value the drive holds, as last read
    // in the once-a-second full read or confirmed by a write's echo.
    drive_cap::Writer capWriter;
    uint16_t capKnown = 0;
    uint32_t capFailures = 0;
    uint32_t capConfirmedAt = 0;
    // Drive tuning: when the last tuning write went out, and whether it failed.
    uint32_t tuningAttemptAt = 0;
    bool tuningFailed = false;

    // A full read carries every tunable register: record what the drive
    // holds, and settle the requests that were waiting for it.
    auto learnTuning = [&](const uint8_t *frame, uint32_t at) {
        portENTER_CRITICAL(&stateMux);
        tuningState.frameAtMs = at;
        for (size_t i = 0; i < drive_tuning::registerCount; ++i) {
            auto &entry = tuningState.registers[i];
            const uint16_t value = drive_tuning::fromFrame(frame, drive_tuning::registers[i]);
            entry.known = true;
            entry.value = value;
            entry.readAtMs = at;
            if (!entry.requested) continue;
            if (value == entry.wanted) {
                entry.verified = true;
                // The drive's own value is back: nothing more is asked for.
                if (entry.restoring) entry.requested = false;
            } else if (entry.echoed && !entry.verified) {
                // Answered, but not taken (or not kept).
                entry.rejected = true;
            }
        }
        portEXIT_CRITICAL(&stateMux);
    };

    auto publishDecoder = [&]() {
        const uint32_t at = millis();
        status.fresh = ossm_hat::fresh(decoder.sample(), at);
        status.ageMs = decoder.sample().sequence ? at-decoder.sample().updatedAtMs:UINT32_MAX;
        status.validFrames=decoder.validFrames(); status.crcErrors=decoder.crcErrors();
        sampleRate.read(at,status.sampleRateHz,status.sampleWindowMs,status.sampleCount);
        status.startupReady=status.fresh && status.sampleRateHz>=30 && status.sampleWindowMs>=500;
        portENTER_CRITICAL(&stateMux);
        publishedSample=decoder.sample(); publishedControls=decoder.controls(); publishedStatus=status;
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

    // The only way a register of the servo is written. For use between two
    // telemetry reads (!awaiting), while `settingsPossible` below. It never
    // moves the motor: ossm_hat::settingRegister() lists what it accepts.
    auto writeRegister = [&](uint16_t reg, uint16_t value) {
        if (!ossm_hat::settingRegister(reg)) {
            ESP_LOGE(tag, "Register 0x%02X is not a setting; not written", static_cast<unsigned>(reg));
            return RegisterWrite{};
        }
        const RegisterWrite write = exchangeWrite(reg, value, decoder);
        if (write.otherMaster && !status.passive) {
            status.passive = true;
            ESP_LOGE(tag, "External/ambiguous RS485 master during a register write; receive only");
        }
        decoder.reset();
        lastByteAt = millis();
        return write;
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
        // Each byte still reaches the same parser and interlocks in order.
        uint8_t received[uart_drain::kChunkBytes];
        auto consume = [&](const uint8_t *chunk, size_t count) {
            now = millis();
            lastByteAt = now;
            if (count != 0) bootSearch.heardByte();
            for (size_t i = 0; i < count; ++i) {
                const uint8_t byte = chunk[i];
                const bool own = ownEcho.push(byte, now, AimFrame::crc16);
                const uint8_t events = decoder.push(byte, now);
                ++bytesSinceSample;
                if ((events & ossm_hat::Decoder::Captured) && awaitingScan) {
                    awaitingScan = false;
                    awaiting = false;
                    finishScan(decoder.capturedException() ? OssmHatRegisterRead::Outcome::Exception
                                                           : OssmHatRegisterRead::Outcome::Words,
                               &decoder);
                }
                if (events & ossm_hat::Decoder::Controls) {
                    const bool stepDir = decoder.controls().modbusEnable == 0;
                    if (!controlsSeen || stepDir != status.stepDirDrive)
                        ESP_LOGW(tag, "Drive in %s", stepDir ? "STEP/DIR control"
                                                             : "RS485 control: it ignores STEP/DIR");
                    controlsSeen = true;
                    status.stepDirDrive = stepDir;
                    // The full read carries the drive's own output cap.
                    if (driveConfig.continuity != 0 && driveConfig.observedAtMs == now) {
                        capKnown = driveConfig.value(drive_cap::outputCapRegister);
                        learnTuning(driveConfig.frame, now);
                    }
                }
                if (events & ossm_hat::Decoder::Telemetry) {
                    bytesSinceSample = 0;
                    crcAtSample = decoder.crcErrors();
                }
                if (events & ossm_hat::Decoder::ExternalRequest)
                    feedbackTimingMark(Stage::RequestSeen, now);
                if ((events & ossm_hat::Decoder::ExternalRequest) && !own) {
                    if (!status.passive) {
                        ESP_LOGI(tag, "External RS485 master detected; receive only until reboot");
                    }
                    status.passive = true;
                    bootSearch.finished();
                    lockedBaud = true;
                    lastFrameAt = now;
                }
                if (events & ossm_hat::Decoder::Telemetry) {
                    feedbackTimingMark(Stage::FrameAccepted, now);
                    if (!status.detected) {
                        ESP_LOGW(tag, "HAT AIM telemetry detected at %lu baud (%s), %lu ms into the search%s",
                                 static_cast<unsigned long>(status.baudRate),
                                 status.passive ? "passive" : "polled",
                                 static_cast<unsigned long>(now - searchStartedAt),
                                 bootSearch.quick() ? " (silent bus)" : "");
                    }
                    bootSearch.finished();
                    status.detected = true;
                    status.discoveryComplete = true;
                    lockedBaud = true;
                    lastFrameAt = now;
                    awaiting = false;
                    sampleRate.accepted(now);
                    // After a gap the control mode read before it counts for
                    // nothing (controlsFresh), so the next poll reads it.
                    if (decoder.controls().continuity != decoder.sample().continuity)
                        controlsPolled = false;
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
        if (awaiting && static_cast<uint32_t>(now - requestAt) >= replyWaitMs) {
            awaiting = false;
            decoder.reset();
            controlsPolled = ossm_hat::controlsPolledAfterLostReply(controlsPolled, awaitingControls);
            awaitingControls = false;
            if (awaitingScan) {
                awaitingScan = false;
                decoder.cancelCapture();
                finishScan(OssmHatRegisterRead::Outcome::NoReply, nullptr);
            }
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
            if ((listeningSweep || status.passive) &&
                slotAge >= (status.passive ? listenSlotMs : bootSearch.listenSlotMs(listenSlotMs))) {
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
        // Settings are written between two telemetry reads, while this board
        // is the bus's one master and the drive is on STEP/DIR.
        const bool settingsPossible = uartReady && lockedBaud && status.detected &&
            !status.passive &&
            ossm_hat::controlsFresh(decoder.controls(), decoder.sample(), now) &&
            decoder.controls().modbusEnable == 0;
        // The Force Limit's output cap.
        {
            portENTER_CRITICAL(&stateMux);
            const uint16_t wanted = capWanted;
            // Published before it is written: until that is done, `known` is
            // still the value before.
            publishedCap.wanted = wanted;
            const bool urgent = capUrgent;
            const bool rewrite = capRewrite;
            // A tuning request holds 0x18 until the drive's own value is back.
            const bool tuningHoldsCap =
                tuningState.registers[drive_tuning::indexOf(drive_tuning::outputCapRegister)].requested;
            portEXIT_CRITICAL(&stateMux);
            const bool capPossible = settingsPossible && capKnown != 0;
            if (capPossible && !tuningHoldsCap && !awaiting && wanted >= drive_cap::minimumRegister &&
                wanted <= drive_cap::maximumRegister + 9 &&
                static_cast<uint32_t>(now - lastByteAt) >= 3U &&
                capWriter.due(wanted, rewrite ? 0 : capKnown, urgent, now)) {
                const RegisterWrite write = writeRegister(drive_cap::outputCapRegister, wanted);
                now = millis();
                capWriter.attempted(write.confirmed, now);
                if (write.confirmed) {
                    capConfirmedAt = now;
                    portENTER_CRITICAL(&stateMux);
                    if (capWanted == wanted) capRewrite = false;
                    portEXIT_CRITICAL(&stateMux);
                } else if (capFailures != UINT32_MAX) {
                    ++capFailures;
                }
                // Also when the drive answered with another value than the
                // one sent: that is what it holds.
                if (write.answered && write.value >= drive_cap::minimumRegister) capKnown = write.value;
            }
            // Drive tuning: at most one register write per pass, spaced like
            // the cap's, and never in the same pass as a cap write (that one
            // has just moved lastByteAt).
            now = millis();
            if (settingsPossible && !status.passive && !awaiting &&
                static_cast<uint32_t>(now - lastByteAt) >= 3U &&
                static_cast<uint32_t>(now - tuningAttemptAt) >=
                    (tuningFailed ? drive_cap::Writer::retryMs : drive_cap::Writer::spacingMs)) {
                int pick = -1;
                uint16_t value = 0;
                uint32_t serial = 0;
                bool restoring = false;
                portENTER_CRITICAL(&stateMux);
                for (size_t i = 0; i < drive_tuning::registerCount && pick < 0; ++i) {
                    auto &entry = tuningState.registers[i];
                    if (!entry.requested || !entry.known || entry.rejected ||
                        entry.value == entry.wanted)
                        continue;
                    const bool allowed = ossm_hat::settingRegister(entry.reg) &&
                        (entry.restoring ? drive_tuning::originalUsable(entry.reg, entry.wanted)
                                         : drive_tuning::writable(entry.reg, entry.wanted, entry.value));
                    if (!allowed) {
                        entry.rejected = true;
                        continue;
                    }
                    pick = static_cast<int>(i);
                    value = entry.wanted;
                    serial = tuningRequestSerial[i];
                    restoring = entry.restoring;
                }
                portEXIT_CRITICAL(&stateMux);
                if (pick >= 0) {
                    const uint16_t reg = drive_tuning::registers[pick];
                    const RegisterWrite write = writeRegister(reg, value);
                    tuningAttemptAt = now = millis();
                    tuningFailed = !write.confirmed;
                    if (reg == drive_tuning::outputCapRegister && write.answered &&
                        write.value >= drive_cap::minimumRegister) {
                        capKnown = write.value;
                        if (write.confirmed) capConfirmedAt = now;
                    }
                    portENTER_CRITICAL(&stateMux);
                    auto &entry = tuningState.registers[pick];
                    if (write.confirmed) ++entry.writes;
                    else ++entry.failures;
                    // Also when the drive answered with another value than
                    // the one sent: that is what it holds.
                    if (write.answered) entry.value = write.value;
                    if (tuningRequestSerial[pick] == serial) entry.echoed = write.confirmed;
                    portEXIT_CRITICAL(&stateMux);
                    // The next read is the full one: it shows whether the
                    // drive kept the value.
                    if (write.confirmed) driveConfigReadAsked.store(true, std::memory_order_relaxed);
                    ESP_LOGD(tag, "Drive tuning: 0x%02X <- %u%s %s", static_cast<unsigned>(reg),
                             static_cast<unsigned>(value), restoring ? " (drive's own)" : "",
                             write.confirmed ? "answered" : "not answered");
                }
            }
            portENTER_CRITICAL(&stateMux);
            tuningState.possible = settingsPossible && !status.passive;
            publishedCap.possible = capPossible && !status.passive;
            publishedCap.unreliable = capWriter.unreliable();
            publishedCap.known = capKnown;
            publishedCap.wanted = capWanted;
            publishedCap.writes = capWriter.writes();
            publishedCap.failures = capFailures;
            publishedCap.confirmedAtMs = capConfirmedAt;
            publishedCap.baudRate = status.baudRate;
            portEXIT_CRITICAL(&stateMux);
        }

        // Read-only standalone polling is allowed only after a complete
        // receive-only baud sweep and a long quiet bus. Once any external
        // master is observed this branch is permanently unavailable.
        const bool standalonePoll = uartReady && !status.passive &&
            !listeningSweep && !awaiting &&
            (lockedBaud || !attempted) &&
            static_cast<uint32_t>(now - lastPollAt) >= pollIntervalMs &&
            static_cast<uint32_t>(now - lastByteAt) >=
                (lockedBaud ? 3U : bootSearch.quietBeforeProbeMs(quietBeforeProbeMs));
        if (standalonePoll) {
            uint8_t request[8];
            // A development register scan read takes this slot. Never in place
            // of a full read that is due (the controls snapshot gates STEP/DIR
            // motion), and at most one in three slots, so telemetry keeps
            // coming at least every 50 ms.
            const bool controlsDue = driveConfigReadAsked.load(std::memory_order_relaxed) ||
                ossm_hat::fullControlPoll(controlsPolled, now, lastControlPollAt);
            portENTER_CRITICAL(&stateMux);
            const bool scanNow = registerReadAsked && lockedBaud && status.detected && !controlsDue &&
                                 static_cast<uint32_t>(now - lastScanAt) >= 50;
            const uint16_t scanStart = registerReadStart, scanCount = registerReadCount;
            if (scanNow) registerReadAsked = false;
            portEXIT_CRITICAL(&stateMux);
            if (awaitingScan) {
                // Its exchange was cut short (a reconnect, a write): say so.
                awaitingScan = false;
                finishScan(OssmHatRegisterRead::Outcome::NoReply, nullptr);
            }
            const bool fullReadAsked = !scanNow &&
                driveConfigReadAsked.exchange(false, std::memory_order_relaxed);
            const bool includeControls = !scanNow && (fullReadAsked ||
                ossm_hat::fullControlPoll(controlsPolled, now, lastControlPollAt));
            const bool widen = followingErrorWanted.load(std::memory_order_relaxed);
            const uint16_t firstRegister = scanNow ? scanStart : includeControls ? 0
                : widen ? ossm_hat::widenedTelemetryStart : ossm_hat::telemetryStart;
            const uint16_t registerCount = scanNow ? scanCount : includeControls ? 26
                : widen ? ossm_hat::widenedTelemetryCount : ossm_hat::telemetryCount;
            const size_t length = AimFrame::buildRead(
                request, ossm_hat::motorId, firstRegister, registerCount);
            decoder.reset();
            decoder.expectRead(ossm_hat::motorId, firstRegister, registerCount, now);
            if (scanNow) {
                decoder.captureNext();
                awaitingScan = true;
                lastScanAt = now;
            }
            if (includeControls) {
                controlsPolled = true;
                lastControlPollAt = now;
            }
            awaitingControls = includeControls;
            awaiting = true;
            attempted = true;
            // A lost reply is asked for again well inside the 100 ms a reading
            // stays usable. While the baud rate is still being searched for,
            // the full wait applies.
            replyWaitMs = lockedBaud ? ossm_hat::pollReplyWaitMs(status.baudRate, registerCount)
                                     : ossm_hat::replyTimeoutMs;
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
    portENTER_CRITICAL(&stateMux);
    for (size_t i = 0; i < drive_tuning::registerCount; ++i)
        tuningState.registers[i].reg = drive_tuning::registers[i];
    portEXIT_CRITICAL(&stateMux);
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
        // detected and homing uses the board's current sensor.
        digitalWrite(Pins::Hat::direction, LOW);
        pinMode(Pins::Hat::direction, OUTPUT);
        reservedWhileOff = true;
        portENTER_CRITICAL(&stateMux);
        publishedStatus.discoveryComplete = true;
        lookupSkipped = true;
        portEXIT_CRITICAL(&stateMux);
        if (ossmHatOffForThisBootOnly())
            Serial.printf("OSSM HAT: off for this boot after an acknowledged RS485 error; next restart uses it again\n");
        else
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
    {
        // Stored by a firmware that moved this board's servo over RS-485;
        // motorSafety.cpp reads it too. Nothing writes or clears it any more.
        Preferences prefs;
        if (prefs.begin("motorGuard", true)) {
            hatExpectedAtBoot = prefs.getBool("requireHat", false);
            prefs.end();
        }
    }
    initialized = true;
    // 4,864 B: the reader used 3,332 of 4,096 B with a HAT answering (Test
    // Rig, 2026-12-12) and 3,604 B while searching for one (emulator).
    if (xTaskCreatePinnedToCore(reader, "ossmHat", 4864, nullptr,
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
    const bool stepDir = publishedStatus.stepDirDrive;
    const uint32_t baudRate = publishedStatus.baudRate;
    portEXIT_CRITICAL(&stateMux);
    Report report;
    report.presence = classify(skipped || ossmHatOff(), checked, detected);
    if (report.presence == Presence::Installed) {
        report.bus = passive ? Bus::ReceiveOnly : stepDir ? Bus::StepDir : Bus::Serial;
        report.baudRate = baudRate;
    }
    return report;
}

OSSM_FAST_CODE OssmHatBusMode getOssmHatBusMode() {
    portENTER_CRITICAL(&stateMux);
    const bool detected = publishedStatus.detected;
    const bool passive = publishedStatus.passive;
    const bool stepDir = publishedStatus.stepDirDrive;
    portEXIT_CRITICAL(&stateMux);
    if (!detected) return OssmHatBusMode::Undetected;
    if (passive) return OssmHatBusMode::ReceiveOnly;
    return stepDir ? OssmHatBusMode::StepDir : OssmHatBusMode::Master;
}

OSSM_FAST_CODE_WHOLE step_dir_interlock::Observation getOssmHatInterlockObservation() {
    portENTER_CRITICAL(&stateMux);
    const auto status = publishedStatus;
    const auto sample = publishedSample;
    const auto controls = publishedControls;
    portEXIT_CRITICAL(&stateMux);
    return ossm_hat::interlockObservation(status, sample, controls, millis());
}

OSSM_FAST_CODE bool readOssmHatTelemetry(OssmHatTelemetry &out) {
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

OSSM_FAST_CODE OssmHatStatus getOssmHatStatus() {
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

OSSM_FAST_CODE bool readOssmHatControlSnapshot(OssmHatControlSnapshot &out) {
    portENTER_CRITICAL(&stateMux);
    out = publishedControls;
    const OssmHatTelemetry sample = publishedSample;
    portEXIT_CRITICAL(&stateMux);
    const uint32_t now = millis();
    out.valid = ossm_hat::controlsFresh(out, sample, now);
    return out.valid;
}

uint32_t requestOssmHatRegisterRead(uint16_t start, uint16_t count) {
    // Never the documented registers (see ossmHat.h), never more than the
    // decoder keeps, never past the 16-bit address space.
    if (start < 0x1A || count == 0 || count > 16 || uint32_t{start} + count > 0x10000U) return 0;
    portENTER_CRITICAL(&stateMux);
    const bool refused = publishedStatus.passive || !publishedStatus.detected;
    uint32_t serial = 0;
    if (!refused) {
        serial = ++registerReadSerial;
        if (serial == 0) serial = ++registerReadSerial;
        registerReadAsked = true;
        registerReadStart = start;
        registerReadCount = count;
        publishedRegisterRead = OssmHatRegisterRead{};
        publishedRegisterRead.serial = serial;
        publishedRegisterRead.start = start;
        publishedRegisterRead.count = count;
    }
    portEXIT_CRITICAL(&stateMux);
    return serial;
}

OssmHatRegisterRead getOssmHatRegisterRead() {
    portENTER_CRITICAL(&stateMux);
    const OssmHatRegisterRead out = publishedRegisterRead;
    portEXIT_CRITICAL(&stateMux);
    return out;
}

void requestOssmHatFollowingError(bool wanted) {
    followingErrorWanted.store(wanted, std::memory_order_relaxed);
}

void requestOssmHatDriveConfigRead() {
    driveConfigReadAsked.store(true, std::memory_order_relaxed);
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

OSSM_FAST_CODE OssmHatOutputCap getOssmHatOutputCap() {
    portENTER_CRITICAL(&stateMux);
    const auto cap = publishedCap;
    portEXIT_CRITICAL(&stateMux);
    return cap;
}

void requestOssmHatOutputCap(uint16_t value, bool urgent) {
    portENTER_CRITICAL(&stateMux);
    if (value != capWanted) capRewrite = false;
    capWanted = value;
    capUrgent = urgent;
    portEXIT_CRITICAL(&stateMux);
}

void requestOssmHatOutputCapRewrite() {
    portENTER_CRITICAL(&stateMux);
    if (capWanted != 0) capRewrite = true;
    portEXIT_CRITICAL(&stateMux);
}

OssmHatTuning getOssmHatTuning() {
    portENTER_CRITICAL(&stateMux);
    const auto tuning = tuningState;
    portEXIT_CRITICAL(&stateMux);
    return tuning;
}

bool requestOssmHatTuning(uint16_t reg, uint16_t value, bool restoring) {
    const int index = drive_tuning::indexOf(reg);
    if (index < 0) return false;
    portENTER_CRITICAL(&stateMux);
    auto &entry = tuningState.registers[index];
    const bool same = entry.requested && entry.wanted == value && entry.restoring == restoring;
    if (!same) {
        ++tuningRequestSerial[index];
        entry.requested = true;
        entry.restoring = restoring;
        entry.wanted = value;
        entry.echoed = false;
        entry.verified = entry.known && entry.value == value;
        entry.rejected = false;
        // Already there and only the drive's own value was asked for.
        if (restoring && entry.verified) entry.requested = false;
    }
    portEXIT_CRITICAL(&stateMux);
    return true;
}

void cancelOssmHatTuning(uint16_t reg) {
    const int index = drive_tuning::indexOf(reg);
    if (index < 0) return;
    portENTER_CRITICAL(&stateMux);
    ++tuningRequestSerial[index];
    tuningState.registers[index].requested = false;
    portEXIT_CRITICAL(&stateMux);
}

#endif  // OSSM_HAT_SERIAL_BACKEND
