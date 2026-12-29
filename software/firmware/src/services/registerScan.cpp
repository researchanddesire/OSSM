#include "registerScan.h"

#include "ossmHat.h"

#if OSSM_HAT_SERIAL_BACKEND && defined(VERSIONDEV)

#include <Arduino.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace registerScan {
namespace {

enum class Mode : uint8_t { Idle, Sweep, Single, Watch };

Mode mode = Mode::Idle;
uint32_t sweepNext = 0;    // next register of the sweep
uint32_t sweepEnd = 0;     // last register, inclusive
uint32_t singleNext = 0;   // block being read one register at a time
uint32_t singleEnd = 0;
uint16_t watchStart = 0, watchCount = 0;
uint32_t serial = 0;       // the read in flight, 0 for none
uint32_t sentAtMs = 0;
uint32_t answered = 0;
uint32_t watchDueMs = 0;
constexpr uint16_t blockSize = 16;
constexpr uint32_t watchEveryMs = 100;
// The reader answers within a telemetry slot; this is a backstop.
constexpr uint32_t giveUpMs = 500;

bool send(uint16_t start, uint16_t count) {
    serial = requestOssmHatRegisterRead(start, count);
    sentAtMs = millis();
    if (serial == 0) {
        Serial.println("RAD_REG_ERROR refused (needs a detected HAT on a bus this board owns)");
        mode = Mode::Idle;
        return false;
    }
    return true;
}

void nextSweepBlock() {
    if (sweepNext > sweepEnd) {
        Serial.printf("RAD_REG_DONE,answered=%lu\n", static_cast<unsigned long>(answered));
        mode = Mode::Idle;
        return;
    }
    const uint32_t left = sweepEnd - sweepNext + 1;
    send(static_cast<uint16_t>(sweepNext), static_cast<uint16_t>(left < blockSize ? left : blockSize));
}

void printWords(const OssmHatRegisterRead &read) {
    for (uint16_t i = 0; i < read.count; ++i) {
        const uint16_t value = read.words[i];
        Serial.printf("RAD_REG,0x%04X,%u,%d,0x%04X\n", static_cast<unsigned>(read.start + i), value,
                      static_cast<int>(static_cast<int16_t>(value)), value);
        ++answered;
    }
}

const char *outcomeName(OssmHatRegisterRead::Outcome outcome) {
    switch (outcome) {
        case OssmHatRegisterRead::Outcome::Exception: return "exception";
        case OssmHatRegisterRead::Outcome::NoReply: return "noreply";
        case OssmHatRegisterRead::Outcome::Refused: return "refused";
        default: return "?";
    }
}

void watchLine(const OssmHatRegisterRead &read) {
    // With the telemetry it is compared against: supply current, output
    // duty, speed.
    OssmHatTelemetry sample;
    const bool have = readOssmHatTelemetry(sample);
    Serial.printf("RAD_REGW,%lu,0x%04X,%.3f,%.2f,%.1f", static_cast<unsigned long>(read.atMs),
                  static_cast<unsigned>(read.start), have ? sample.currentAmps : 0.0f,
                  have ? sample.outputPercent : 0.0f, have ? sample.speedRpm : 0.0f);
    for (uint16_t i = 0; i < read.count; ++i)
        Serial.printf(",%d", static_cast<int>(static_cast<int16_t>(read.words[i])));
    Serial.print('\n');
}

}  // namespace

bool consoleCommand(const char *command) {
    if (strncmp(command, "regscan", 7) == 0 && (command[7] == '\0' || command[7] == ' ')) {
        unsigned long start = 0x1A, end = 0xFF;
        const char *rest = command + 7;
        if (*rest == ' ') {
            char *after = nullptr;
            start = strtoul(rest + 1, &after, 0);
            end = (after && *after == ' ') ? strtoul(after + 1, nullptr, 0) : start + blockSize - 1;
        }
        if (start < 0x1A || end < start || end > 0xFFFF) {
            Serial.println("RAD_REG_ERROR range (start 0x1A or above, end at most 0xFFFF)");
            return true;
        }
        Serial.printf("RAD_REG_START,0x%04lX,0x%04lX\n", start, end);
        mode = Mode::Sweep;
        sweepNext = start;
        sweepEnd = end;
        answered = 0;
        nextSweepBlock();
        return true;
    }
    if (strncmp(command, "regwatch", 8) == 0 && (command[8] == '\0' || command[8] == ' ')) {
        const char *rest = command + 8;
        if (strcmp(rest, " off") == 0 || *rest == '\0') {
            mode = Mode::Idle;
            serial = 0;
            Serial.println("RAD_REGW_OFF");
            return true;
        }
        char *after = nullptr;
        const unsigned long start = strtoul(rest + 1, &after, 0);
        const unsigned long count = (after && *after == ' ') ? strtoul(after + 1, nullptr, 0) : 1;
        if (start < 0x1A || count == 0 || count > blockSize || start + count > 0x10000UL) {
            Serial.println("RAD_REG_ERROR range (start 0x1A or above, 1 to 16 registers)");
            return true;
        }
        Serial.println("RAD_REGW_COLUMNS ms,start,supplyA,duty,rpm,words...");
        mode = Mode::Watch;
        watchStart = static_cast<uint16_t>(start);
        watchCount = static_cast<uint16_t>(count);
        serial = 0;
        watchDueMs = millis();
        return true;
    }
    return false;
}

bool consoleBusy() { return mode != Mode::Idle; }

void consolePoll() {
    if (mode == Mode::Idle) return;
    const uint32_t now = millis();
    if (mode == Mode::Watch && serial == 0) {
        if (static_cast<int32_t>(now - watchDueMs) >= 0) {
            watchDueMs = now + watchEveryMs;
            send(watchStart, watchCount);
        }
        return;
    }
    if (serial == 0) return;
    const OssmHatRegisterRead read = getOssmHatRegisterRead();
    const bool done = read.serial == serial && read.outcome != OssmHatRegisterRead::Outcome::Pending;
    if (!done && now - sentAtMs < giveUpMs) return;
    serial = 0;
    if (mode == Mode::Watch) {
        if (done && read.outcome == OssmHatRegisterRead::Outcome::Words) watchLine(read);
        else Serial.printf("RAD_REGW_MISS,%s\n", done ? outcomeName(read.outcome) : "timeout");
        return;
    }
    if (done && read.outcome == OssmHatRegisterRead::Outcome::Words) printWords(read);
    if (mode == Mode::Sweep) {
        const uint32_t count = read.count;
        if (!done || read.outcome != OssmHatRegisterRead::Outcome::Words) {
            // A block can be refused for one register in it: one at a time.
            Serial.printf("RAD_REG_BLOCK,0x%04lX,%s,exception=%u\n", static_cast<unsigned long>(sweepNext),
                          done ? outcomeName(read.outcome) : "timeout", static_cast<unsigned>(read.exception));
            const uint32_t left = sweepEnd - sweepNext + 1;
            singleNext = sweepNext;
            singleEnd = sweepNext + (left < blockSize ? left : blockSize) - 1;
            sweepNext = singleEnd + 1;
            mode = Mode::Single;
            send(static_cast<uint16_t>(singleNext), 1);
            return;
        }
        sweepNext += count;
        nextSweepBlock();
        return;
    }
    // Mode::Single
    if (!done || read.outcome != OssmHatRegisterRead::Outcome::Words)
        Serial.printf("RAD_REG_NONE,0x%04lX,%s,exception=%u\n", static_cast<unsigned long>(singleNext),
                      done ? outcomeName(read.outcome) : "timeout", static_cast<unsigned>(read.exception));
    if (++singleNext <= singleEnd) {
        send(static_cast<uint16_t>(singleNext), 1);
        return;
    }
    mode = Mode::Sweep;
    nextSweepBlock();
}

}  // namespace registerScan

#else

namespace registerScan {
bool consoleCommand(const char *) { return false; }
void consolePoll() {}
bool consoleBusy() { return false; }
}  // namespace registerScan

#endif
