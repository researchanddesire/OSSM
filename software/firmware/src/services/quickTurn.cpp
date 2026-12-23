// BENCH ONLY, never part of a release or a pull request.
#include "quickTurn.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "constants/Config.h"
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/board.h"
#include "services/motorSafety.h"
#include "services/stepper.h"

namespace sml = boost::sml;
using namespace sml;

namespace quick_turn {
namespace {

// A carriage this far past the end of its stroke, or this far behind the
// OSSM's zero (8 to 9 mm before the end stop), is braked hard at once.
constexpr float pastEndMm = 35, behindZeroMm = 1;
constexpr float hardBrakeMmS2 = 1000;
constexpr float topSpeed = 8;
// The one who plays has to keep talking: the speed goes to 0 this long after
// the last word over USB.
constexpr uint32_t nobodyThereMs = 2000;

enum class Phase : uint8_t { Idle, Armed, Zero, Back, Done };
struct Mark {
    uint32_t ms = 0;
    float mm = NAN;
};
// The 0 is written at a place of the way out, the new speed so long after the
// motor loop has got the 0. `past` the page: straight to the motor loop too.
struct Order {
    float fromMm = 0, back = 0;
    uint32_t afterMs = 0;
    bool past = false;
};
struct Report {
    float speed = 0, back = 0, endMm = 0;
    bool repaired = false, past = false;
    Mark zeroSent, zeroTaken, backSent, backTaken, far, over;
};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Order order;      // under mux
Report report;    // the watcher's until the phase is Done
std::atomic<Phase> phase{Phase::Idle};
std::atomic<bool> withRepair{false}, trippedNow{false}, tripTold{false};
std::atomic<float> tripMm{NAN};
TaskHandle_t watcher = nullptr;

// Console task only.
uint32_t lastWordMs = 0;
bool announced = false;

int hundredths(float mm) { return std::isfinite(mm) ? static_cast<int>(std::lround(mm * 100)) : -99999; }

bool inMode() {
    return stateMachine != nullptr && (stateMachine->is("simplePenetration.idle"_s) || stateMachine->is("simplePenetration"_s));
}

float placeMm() { return -static_cast<float>(stepper->getCurrentPosition()) / Config::Driver::stepsPerMM; }

float endMm() {
    return std::fabs(settings.stroke / 100.0f * calibration.measuredStrokeSteps) / Config::Driver::stepsPerMM;
}

void brakeHard(float mm) {
    writeBleSpeed(0, true);
    stepper->setAcceleration(static_cast<int32_t>(hardBrakeMmS2 * Config::Driver::stepsPerMM));
    stepper->applySpeedAcceleration();
    stepper->stopMove();
    tripMm = mm;
    trippedNow = true;
    phase = Phase::Idle;
}

// As Bluetooth sets the speed: the page task hands it to the motor loop at its
// next look. `past` the page, the motor loop has it at once.
void turnTo(float speed, bool past) {
    writeBleSpeed(speed, true);
    if (past) settings.speed = speed;
}

// Once a millisecond: turns the dial at the ordered place, and writes down
// when each value has reached the motor loop.
void watch(void *) {
    TickType_t wake = xTaskGetTickCount();
    float before = NAN;
    uint32_t looks = 0;
    bool there = false;
    for (;;) {
        vTaskDelayUntil(&wake, 1);
        if (looks++ % 10 == 0) there = inMode() && stepperFrame == StepperFrame::Native;
        if (!there || trippedNow) {
            before = NAN;
            continue;
        }
        const uint32_t now = millis();
        const float mm = placeMm(), end = endMm();
        if (mm > end + pastEndMm || mm < -behindZeroMm) {
            brakeHard(mm);
            continue;
        }
        const Phase at = phase.load();
        portENTER_CRITICAL(&mux);
        const Order wanted = order;
        portEXIT_CRITICAL(&mux);
        if (at == Phase::Armed) {
            if (before < wanted.fromMm && mm >= wanted.fromMm) {
                report = Report{};
                report.speed = settings.speed;
                report.back = wanted.back;
                report.repaired = withRepair;
                report.past = wanted.past;
                report.endMm = end;
                turnTo(0, wanted.past);
                report.zeroSent = {now, mm};
                report.far = {now, mm};
                phase = Phase::Zero;
            }
        } else if (at == Phase::Zero || at == Phase::Back) {
            if (report.zeroTaken.ms == 0 && settings.speed < 1) report.zeroTaken = {now, mm};
            if (at == Phase::Zero && report.zeroTaken.ms != 0 && now - report.zeroTaken.ms >= wanted.afterMs) {
                turnTo(wanted.back, wanted.past);
                report.backSent = {now, mm};
                phase = Phase::Back;
            }
            if (at == Phase::Back && report.backTaken.ms == 0 && report.zeroTaken.ms != 0 && settings.speed >= 1)
                report.backTaken = {now, mm};
            if (mm > report.far.mm) report.far = {now, mm};
            if (report.over.ms == 0 && mm > end + 0.1f) report.over = {now, mm};
            const uint32_t since = now - report.zeroSent.ms;
            if ((at == Phase::Back && since > 400 && mm < report.far.mm - 3) || since > 15000) {
                writeBleSpeed(0, true);
                phase = Phase::Done;
            }
        }
        before = mm;
    }
}

bool openMode() {
    if (stateMachine == nullptr || !stateMachine->is("menu.idle"_s) || !calibration.isHomed) return false;
    if (watcher == nullptr && xTaskCreatePinnedToCore(watch, "bench-turn", 4096, nullptr, 20, &watcher, 0) != pdPASS)
        return false;
    trippedNow = false;
    tripTold = false;
    phase = Phase::Idle;
    USE_SPEED_KNOB_AS_LIMIT = false;
    writeBleSpeed(0, true);
    bleState.startingUnderBluetoothSpeed = true;
    const bool opened = pressMenuEntryForRemote(Menu::SimplePenetration);
    bleState.startingUnderBluetoothSpeed = false;
    if (!opened) USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
    return opened;
}

void announce() {
    static const char *const names[] = {"idle", "armed", "zero", "back", "done"};
    const char *state = "other";
    if (stateMachine != nullptr) {
        if (inMode()) state = "simplePenetration.idle";
        else if (stateMachine->is("menu.idle"_s)) state = "menu.idle";
    }
    Serial.printf("RAD_TURN {\"bench\":\"quick turn\",\"state\":\"%s\",\"homed\":%s,\"speed\":%d,\"stroke\":%d,\"repaired\":%d,"
                  "\"at\":%d,\"end\":%d,\"phase\":\"%s\",\"moving\":%s,\"tripped\":%s}\n",
                  state, calibration.isHomed ? "true" : "false", static_cast<int>(settings.speed),
                  static_cast<int>(settings.stroke), withRepair ? 1 : 0, hundredths(placeMm()), hundredths(endMm()),
                  names[static_cast<int>(phase.load())], stepper->isRunning() ? "true" : "false", trippedNow ? "true" : "false");
}

// In one piece, so that no other task's line can come between.
void tellReport(const Report &r) {
    char line[360];
    int used = snprintf(line, sizeof(line), "RAD_TURN_DONE {\"speed\":%d,\"back\":%d,\"repaired\":%d,\"past_page\":%d,\"end\":%d,\"past\":%d",
                        static_cast<int>(r.speed), static_cast<int>(r.back), r.repaired ? 1 : 0, r.past ? 1 : 0,
                        hundredths(r.endMm), hundredths(r.far.mm - r.endMm));
    const auto add = [&](const char *name, const Mark &mark) {
        if (used < 0 || used >= static_cast<int>(sizeof(line)) - 1) return;
        used += mark.ms == 0 ? snprintf(line + used, sizeof(line) - used, ",\"%s\":null", name)
                             : snprintf(line + used, sizeof(line) - used, ",\"%s\":[%d,%d]", name,
                                        static_cast<int>(mark.ms - r.zeroSent.ms), hundredths(mark.mm));
    };
    add("zeroSent", r.zeroSent);
    add("zeroTaken", r.zeroTaken);
    add("backSent", r.backSent);
    add("backTaken", r.backTaken);
    add("over", r.over);
    add("far", r.far);
    Serial.printf("%s}\n", line);
}

}  // namespace

bool repaired() { return withRepair.load(); }

bool consoleCommand(const char *command) {
    if (strncmp(command, "turn", 4) != 0 || (command[4] != '\0' && command[4] != ' ')) return false;
    lastWordMs = millis();
    const char *rest = command + 4;
    while (*rest == ' ') ++rest;
    float a = 0, b = 0;
    unsigned number = 0;
    char name[8] = {};
    if (strcmp(rest, "alive") == 0) {
    } else if (*rest == '\0') {
        announce();
    } else if (strcmp(rest, "open") == 0) {
        Serial.printf("RAD_TURN_OPEN %s\n", openMode() ? "ok" : "refused");
    } else if (sscanf(rest, "stroke %f", &a) == 1 && a >= 0 && a <= 60 && settings.speed < 1) {
        play_controls::setRemoteControl(PlayControls::STROKE, a);
        Serial.printf("RAD_TURN_STROKE %d\n", static_cast<int>(a));
    } else if (sscanf(rest, "speed %f", &a) == 1 && a >= 0 && a <= topSpeed && (a < 1 || (inMode() && !trippedNow))) {
        writeBleSpeed(a, true);
        Serial.printf("RAD_TURN_SPEED %d\n", static_cast<int>(a));
    } else if (sscanf(rest, "repair %u", &number) == 1 && number <= 1 && settings.speed < 1 && !stepper->isRunning()) {
        withRepair = number == 1;
        Serial.printf("RAD_TURN_REPAIR %u\n", number);
    } else if (sscanf(rest, "%7s %f %u %f", name, &a, &number, &b) == 4 && (strcmp(name, "at") == 0 || strcmp(name, "past") == 0) &&
               inMode() && !trippedNow && a > 20 && a < endMm() - 5 && number >= 1 && number <= 500 && b >= 1 && b <= topSpeed &&
               settings.speed < 1 && phase.load() == Phase::Idle) {
        portENTER_CRITICAL(&mux);
        order = {a, b, number, name[0] == 'p'};
        portEXIT_CRITICAL(&mux);
        phase = Phase::Armed;
        Serial.printf("RAD_TURN_ARMED %d %u %d %d\n", hundredths(a), number, static_cast<int>(b), name[0] == 'p' ? 1 : 0);
    } else if (strcmp(rest, "leave") == 0) {
        phase = Phase::Idle;
        writeBleSpeed(0, true);
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
        Serial.println("RAD_TURN_LEAVE");
    } else {
        Serial.println("RAD_TURN_ERROR");
    }
    return true;
}

void consolePoll() {
    if (!announced) {
        announced = true;
        Serial.println("RAD_TURN_BENCH quick turn of the dial: a bench build, never a release");
    }
    if (trippedNow && !tripTold.exchange(true)) Serial.printf("RAD_TURN_TRIP %d\n", hundredths(tripMm.load()));
    if (phase.load() == Phase::Done) {
        tellReport(report);
        phase = Phase::Idle;
    }
    if (settings.speedBLE.has_value() && *settings.speedBLE >= 1 && millis() - lastWordMs > nobodyThereMs && inMode()) {
        phase = Phase::Idle;
        writeBleSpeed(0, true);
        Serial.println("RAD_TURN_NOBODY stopped");
    }
}

}  // namespace quick_turn
