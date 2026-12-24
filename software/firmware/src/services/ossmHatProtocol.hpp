#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "AimFrame.h"
#include "ossmHat.h"

// Register map, CRC and leading-zero handling follow Alex Warner's
// feature/rs485-hat-aim57-test (KinkyMakers/OSSM-Hardware, faa79768).
// AimFrame is imported unchanged under Software/lib/AimFrame.
namespace ossm_hat {

constexpr uint8_t motorId = 1;
constexpr uint16_t telemetryStart = 0x0E;
constexpr uint16_t telemetryCount = 10;
// The telemetry read widened to carry the following error (0x0C/0x0D).
constexpr uint16_t followingErrorRegister = 0x0C;
constexpr uint16_t widenedTelemetryStart = followingErrorRegister;
constexpr uint16_t widenedTelemetryCount = telemetryCount + (telemetryStart - followingErrorRegister);
constexpr uint32_t replyTimeoutMs = 100;

// How long the bus's one master waits for the reply to a telemetry read
// before it asks again: the request and the whole reply at this baud rate,
// plus 15 ms for the drive to answer (it takes about 1 ms). Consumers such as
// homing accept a reading for 100 ms, so one lost reply must cost less than
// that: at 19200 baud the next reading is 55 to 75 ms after the last one.
constexpr uint32_t pollReplyWaitMs(uint32_t baudRate, uint16_t registers) {
    if (baudRate == 0) return replyTimeoutMs;
    // Request 8 bytes; reply address, function, count, two bytes a register, CRC.
    const uint32_t bytes = 8U + 5U + 2U * registers;
    const uint32_t wait = bytes * 10U * 1000U / baudRate + 15U;
    return wait < replyTimeoutMs ? wait : replyTimeoutMs;
}

inline bool fresh(const OssmHatTelemetry &sample, uint32_t now) {
    return sample.sequence != 0 &&
           static_cast<uint32_t>(now - sample.updatedAtMs) <= ossmHatFreshnessMs;
}

inline bool controlsFresh(const OssmHatControlSnapshot &controls,
                          const OssmHatTelemetry &sample, uint32_t now) {
    return controls.valid && controls.continuity != 0 && fresh(sample, now) &&
           controls.continuity == sample.continuity &&
           static_cast<uint32_t>(now - controls.updatedAtMs) <= 2000;
}

// What the reader knows, as the STEP/DIR interlock asks for it.
inline step_dir_interlock::Observation interlockObservation(
    const OssmHatStatus &status, const OssmHatTelemetry &sample,
    const OssmHatControlSnapshot &controls, uint32_t now) {
    step_dir_interlock::Observation seen;
    seen.hatDetected = status.detected;
    seen.receiveOnly = status.passive;
    seen.telemetryFresh = fresh(sample, now);
    seen.controlsFresh = controlsFresh(controls, sample, now);
    seen.modbusEnable = controls.modbusEnable;
    return seen;
}

// Whether the next poll is the full read, registers 0x00 to 0x19: the first
// one, and one a second after it.
inline bool fullControlPoll(bool controlsPolled, uint32_t now, uint32_t lastControlPoll) {
    return !controlsPolled || static_cast<uint32_t>(now - lastControlPoll) >= 1000;
}

// Whether the once-a-second full read still counts as made after a reply was
// lost. The controls snapshot is trusted for 2000 ms, and STEP/DIR motion
// needs it: with the next full read a second away, one lost reply let the
// snapshot reach that age, the motion gate closed for an instant and the
// running pattern ended without a word (Simple Penetration at 100 % on a
// 19 V machine, 3 of 19 runs of 25 s, 2026-12-08). A full read that got no
// reply is asked for again on the next poll.
inline bool controlsPolledAfterLostReply(bool controlsPolled, bool lostReplyWasFullRead) {
    return controlsPolled && !lostReplyWasFullRead;
}

// The servo's registers that this firmware may write (FC06): its internal
// acceleration ramp (0x03), the gains of its speed and position loops (0x05 to
// 0x08) and its output cap (0x18). They are settings: none of them asks for a
// move, and the servo keeps them in RAM, so switching the motor's power off and
// on brings its own values back.
//
// Every other register is refused. A write to the target speed (0x02) or the
// target position (0x0C, 0x0D) is a move that no interlock has seen, and so is
// switching the output back on (0x01) once the shaft was turned without it.
// 0x00 takes the servo out of STEP/DIR control, 0x09 to 0x0B change what a pulse
// means, 0x14 saves everything to the servo's flash, and with another address
// (0x15) or encoder count (0x16, 0x17) this firmware loses the servo or its
// place.
constexpr bool settingRegister(uint16_t reg) {
    return reg == 0x03 || (reg >= 0x05 && reg <= 0x08) || reg == 0x18;
}

class SampleRate {
  public:
    void accepted(uint32_t now) {
        if (count_ && static_cast<uint32_t>(now - last_) > ossmHatFreshnessMs) {
            count_ = 0;
            next_ = 0;
        }
        times_[next_] = now;
        next_ = (next_ + 1) % capacity;
        if (count_ < capacity) ++count_;
        last_ = now;
    }

    void read(uint32_t now, float &hz, uint32_t &windowMs, uint16_t &count) const {
        count = 0;
        uint32_t first = last_;
        for (uint16_t i = 0; i < count_; ++i) {
            const uint16_t index = (next_ + capacity - count_ + i) % capacity;
            if (static_cast<uint32_t>(now - times_[index]) <= 1000) {
                if (count == 0) first = times_[index];
                ++count;
            }
        }
        windowMs = count > 1 ? static_cast<uint32_t>(last_ - first) : 0;
        hz = windowMs ? static_cast<float>(count - 1) * 1000.0f / windowMs : 0;
    }

  private:
    static constexpr uint16_t capacity = 64;
    uint32_t times_[capacity] = {};
    uint16_t next_ = 0;
    uint16_t count_ = 0;
    uint32_t last_ = 0;
};

// A byte-stream parser rather than an RTU master: the independent PC guard
// remains the sole transmitting master whenever present. Requests are matched
// to replies so a random FC03 response cannot be assigned the wrong registers.
class Decoder {
  public:
    enum Event : uint8_t { None = 0, ExternalRequest = 1, Telemetry = 2, Controls = 4, Captured = 8 };

    // Development register scan (src/services/registerScan.cpp): keep the
    // words of the next correlated reply, or the exception code of the next
    // exception reply, and report it as Captured. At most capturedMax words.
    static constexpr uint16_t capturedMax = 16;
    void captureNext() {
        capture_ = true;
        capturedException_ = 0;
        capturedCount_ = 0;
    }
    void cancelCapture() { capture_ = false; }
    uint16_t capturedStart() const { return capturedStart_; }
    uint16_t capturedCount() const { return capturedCount_; }
    uint16_t capturedWord(uint16_t index) const { return index < capturedMax ? captured_[index] : 0; }
    // 0 for a normal reply; the Modbus exception code otherwise.
    uint8_t capturedException() const { return capturedException_; }

    explicit Decoder(OssmHatDriveConfig *driveConfig = nullptr) : driveConfig_(driveConfig) {}

    void reset() {
        used_ = 0;
        pending_ = false;
        capture_ = false;
    }

    void expectRead(uint8_t id, uint16_t start, uint16_t count, uint32_t now) {
        pending_ = true;
        pendingId_ = id;
        start_ = start;
        count_ = count;
        requestedAt_ = now;
    }

    uint8_t push(uint8_t byte, uint32_t now) {
        if (used_ == sizeof(buffer_)) discard(1);
        buffer_[used_++] = byte;
        uint8_t events = None;
        while (used_ >= 2) {
            const uint8_t id = buffer_[0];
            const uint8_t fc = buffer_[1];
            if (id == 0 || id > 247) {
                discard(1);  // includes the HAT's known leading 0x00 glitch
                continue;
            }
            if (fc == AimFrame::fcReadHolding) {
                if (used_ < 3) break;
                // Only an outstanding matching request establishes a reply's
                // length. Unsolicited/noisy FC03 headers cannot hold the
                // parser waiting for an invented large byte count.
                const bool possibleReply = pending_ && id == pendingId_ &&
                    buffer_[2] == 2 * count_ &&
                    static_cast<uint32_t>(now - requestedAt_) <= replyTimeoutMs;
                const size_t replyLength = possibleReply ? 5 + buffer_[2] : 0;
                // Requests have eight bytes and an address/count pair. Check
                // these first; a reply's byte count is not a register address.
                if (used_ >= 8) {
                    const uint16_t reg = AimFrame::be16(buffer_ + 2);
                    const uint16_t count = AimFrame::be16(buffer_ + 4);
                    if (count > 0 && count <= AimFrame::maxReadCount &&
                        reg < 0x1A && reg + count <= 0x1A && crcOk(8)) {
                        expectRead(id, reg, count, now);
                        ++validFrames_;
                        events |= ExternalRequest;
                        discard(8);
                        continue;
                    }
                }
                if (possibleReply && used_ >= replyLength) {
                    if (crcOk(replyLength)) {
                        ++validFrames_;
                        if (pending_ && id == pendingId_ &&
                            buffer_[2] == 2 * count_ &&
                            static_cast<uint32_t>(now - requestedAt_) <= replyTimeoutMs) {
                            if (id == motorId && start_ <= telemetryStart &&
                                start_ + count_ >= telemetryStart + telemetryCount) {
                                decode(now);
                                events |= Telemetry;
                            }
                            if (capture_ && id == motorId) {
                                capture_ = false;
                                capturedStart_ = start_;
                                capturedCount_ = count_ < capturedMax ? count_ : capturedMax;
                                for (uint16_t i = 0; i < capturedCount_; ++i)
                                    captured_[i] = AimFrame::be16(buffer_ + 3 + 2 * i);
                                events |= Captured;
                            }
                            if (id == motorId && start_ == 0 && count_ >= 2) {
                                acceptControls(now);
                                events |= Controls;
                            }
                            pending_ = false;
                        }
                        discard(replyLength);
                        continue;
                    }
                    ++crcErrors_;
                    discard(1);
                    continue;
                }
                if (used_ < 8 || (possibleReply && used_ < replyLength)) break;
                ++crcErrors_;
                discard(1);
                continue;
            }
            // Observe the guard's emergency register writes as external bus
            // ownership too. The servo echoes this board's own writes, and the
            // reader tells those apart (drive_cap::LateEcho); every other
            // matching frame establishes external ownership.
            if (fc == AimFrame::fcWriteSingle || fc == AimFrame::fcMove ||
                fc == AimFrame::fcMoveAbsolute) {
                if (used_ < 8) break;
                if (crcOk(8)) {
                    pending_ = false;
                    ++validFrames_;
                    events |= ExternalRequest;
                    discard(8);
                    continue;
                }
            } else if (fc == AimFrame::fcWriteMultiple) {
                if (used_ < 8) break;
                // A normal FC10 acknowledgement is eight bytes, regardless
                // of the variable-length request's byte-count field.
                if (used_ >= 8 && crcOk(8)) {
                    pending_ = false;
                    ++validFrames_;
                    events |= ExternalRequest;
                    discard(8);
                    continue;
                }
                const size_t length = 9 + buffer_[6];
                if (length <= sizeof(buffer_) && used_ < length) break;
                if (length <= sizeof(buffer_) && crcOk(length)) {
                    pending_ = false;
                    ++validFrames_;
                    events |= ExternalRequest;
                    discard(length);
                    continue;
                }
            } else if (fc == (AimFrame::fcReadHolding | 0x80)) {
                if (used_ < 5) break;
                if (crcOk(5)) {
                    if (capture_ && pending_ && id == pendingId_) {
                        capture_ = false;
                        capturedStart_ = start_;
                        capturedCount_ = 0;
                        capturedException_ = buffer_[2] ? buffer_[2] : 0xFF;
                        events |= Captured;
                    }
                    pending_ = false;
                    ++validFrames_;
                    discard(5);
                    continue;
                }
            }
            discard(1);
        }
        return events;
    }

    const OssmHatTelemetry &sample() const { return sample_; }
    const OssmHatControlSnapshot &controls() const { return controls_; }
    uint32_t validFrames() const { return validFrames_; }
    uint32_t crcErrors() const { return crcErrors_; }

  private:
    bool crcOk(size_t length) const {
        const uint16_t crc = AimFrame::crc16(buffer_, length - 2);
        return buffer_[length - 2] == (crc & 0xFF) &&
               buffer_[length - 1] == (crc >> 8);
    }

    void discard(size_t count) {
        used_ -= count;
        if (used_) std::memmove(buffer_, buffer_ + count, used_);
    }

    uint16_t word(uint16_t reg) const {
        return AimFrame::be16(buffer_ + 3 + 2 * (reg - start_));
    }

    void acceptControls(uint32_t now) {
        controls_.valid = true;
        controls_.modbusEnable = word(0);
        controls_.outputEnable = word(1);
        controls_.updatedAtMs = now;
        controls_.continuity = sample_.continuity;
        if (driveConfig_ == nullptr) return;
        driveConfig_->continuity = 0;
        if (count_ != 26) return;
        std::memcpy(driveConfig_->frame, buffer_, sizeof(driveConfig_->frame));
        driveConfig_->observedAtMs = now;
        driveConfig_->continuity = sample_.continuity;
    }

    void decode(uint32_t now) {
        if (sample_.sequence == 0 ||
            static_cast<uint32_t>(now - sample_.updatedAtMs) > ossmHatFreshnessMs) {
            ++sample_.continuity;
            if (sample_.continuity == 0) ++sample_.continuity;
        }
        const uint32_t raw = static_cast<uint32_t>(word(0x16)) |
                             (static_cast<uint32_t>(word(0x17)) << 16);
        sample_.positionCounts = static_cast<int32_t>(raw);
        sample_.alarm = word(0x0E);
        sample_.currentAmps = static_cast<float>(word(0x0F)) / 2000.0f;
        sample_.voltageVolts = static_cast<float>(word(0x11)) / 327.0f;
        sample_.speedRpm = static_cast<int16_t>(word(0x10)) / 10.0f;
        sample_.temperatureC = static_cast<float>(word(0x12));
        sample_.outputPercent = static_cast<int16_t>(word(0x13)) * (100.0f / 32768.0f);
        if (start_ <= followingErrorRegister && start_ + count_ >= followingErrorRegister + 2) {
            // Low word first, like the position.
            const uint32_t error = static_cast<uint32_t>(word(followingErrorRegister)) |
                                   (static_cast<uint32_t>(word(followingErrorRegister + 1)) << 16);
            sample_.followingErrorCounts = static_cast<int32_t>(error);
            sample_.followingErrorKnown = true;
            sample_.followingErrorAtMs = now;
            sample_.followingErrorSpeedRpm = sample_.speedRpm;
        }
        sample_.updatedAtMs = now;
        ++sample_.sequence;
        if (sample_.sequence == 0) ++sample_.sequence;
    }

    uint8_t buffer_[96] = {};
    size_t used_ = 0;
    bool pending_ = false;
    uint8_t pendingId_ = 0;
    uint16_t start_ = 0;
    uint16_t count_ = 0;
    uint32_t requestedAt_ = 0;
    OssmHatTelemetry sample_;
    OssmHatControlSnapshot controls_;
    OssmHatDriveConfig *driveConfig_;
    bool capture_ = false;
    uint16_t capturedStart_ = 0;
    uint16_t capturedCount_ = 0;
    uint8_t capturedException_ = 0;
    uint16_t captured_[capturedMax] = {};
    uint32_t validFrames_ = 0;
    uint32_t crcErrors_ = 0;
};

}  // namespace ossm_hat
