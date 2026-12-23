// BENCH ONLY, never part of a release or a pull request.
#include "benchBrake.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "constants/Config.h"
#include "ossm/state/calibration.h"
#include "services/driveGuard.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/stepper.h"

namespace bench_brake {
namespace {
constexpr float stepsPerMm = Config::Driver::stepsPerMM;
constexpr float turnedMm = 0.3f;          // the command is this far back again: the stroke is over
constexpr uint32_t carriageLateMs = 100;  // the carriage gets there after the command

// One way out or back. All places in mm out from where the counter is zero.
struct Leg {
    uint32_t number = 0, atMs = 0;
    int way = 0;
    float from = 0, end = 0, target = NAN, carriage = NAN;
    float leastShare = 1, mostShare = 0, top = 0, hitAt = NAN, hitEnd = NAN;
    unsigned asks = 0;
    bool old = false;
};
constexpr unsigned kept = 24;

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Leg legs[kept];                       // under mux, with the two numbers
unsigned written = 0, printed = 0;
float mostAsked = NAN, leastAsked = NAN;  // under mux
unsigned asks = 0;                    // under mux

// The peak. `every` strokes one comes, each time later on the way.
struct Plan {
    float volts = NAN, at = NAN;      // at: mm, for a single one
    unsigned every = 0, count = 0;    // a series
    bool old = false;
    unsigned id = 0;                  // every new plan counts from its start
};
Plan plan;                            // under mux
std::atomic<bool> watching{false}, oldNow{false}, fenced{false};
std::atomic<float> fenceMm{NAN};
std::atomic<uint32_t> longestGapUs{0};
TaskHandle_t task = nullptr;

float axisOf(StepperFrame frame) { return frame == StepperFrame::StrokeEngine ? 1.0f : -1.0f; }

void keep(const Leg &leg) {
    portENTER_CRITICAL(&mux);
    legs[written++ % kept] = leg;
    portEXIT_CRITICAL(&mux);
}

// 1000 times a second: only reads counters, and pretends the peak.
void look(void *) {
    Leg now, over;
    bool open = false, waiting = false;
    uint32_t number = 0, waitUntil = 0, sequence = 0, lastUs = 0;
    float carriageMost = NAN, carriageLeast = NAN, before = NAN;
    int sinceHit = -1;                // ways since the last peak
    unsigned outs = 0, hits = 0, planId = 0;
    StepperFrame was = stepperFrame;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, 1);
        if (!watching.load()) {
            open = waiting = false;
            sinceHit = -1;
            outs = hits = 0;
            lastUs = 0;
            continue;
        }
        const uint32_t us = micros(), ms = millis();
        if (lastUs != 0 && us - lastUs > longestGapUs.load()) longestGapUs = us - lastUs;
        lastUs = us;
        const StepperFrame frame = stepperFrame;
        const float axis = axisOf(frame);
        const float mm = axis * static_cast<float>(stepper->getCurrentPosition()) / stepsPerMm;
        const float last = before;
        before = mm;
        MotorPositionSample sample;
        if (readMotorPositionSample(sample) && sample.sequence != sequence) {
            sequence = sample.sequence;
            const float carriage = axis * sample.positionMm;
            if (!(carriage <= carriageMost)) carriageMost = carriage;
            if (!(carriage >= carriageLeast)) carriageLeast = carriage;
        }
        if (waiting && static_cast<int32_t>(ms - waitUntil) >= 0) {
            waiting = false;
            over.carriage = over.way > 0 ? carriageMost : carriageLeast;
            keep(over);
        }
        if (frame != was) {           // another mode has begun, with another zero
            was = frame;
            open = waiting = false;
            carriageMost = carriageLeast = before = NAN;
            portENTER_CRITICAL(&mux);
            mostAsked = leastAsked = NAN;
            portEXIT_CRITICAL(&mux);
        }
        if (!open) {
            if (!stepper->isRunning()) continue;
            open = true;
            now = Leg();
            now.from = now.end = mm;
            continue;
        }
        const float share = driveGuard::accelShare();
        const float speed = std::fabs(stepper->getSpeedInMilliHz() / 1000.0f / stepsPerMm);
        if (now.way == 0) {
            if (std::fabs(mm - now.from) < turnedMm) continue;
            now.way = mm > now.from ? 1 : -1;
        }
        if (share < now.leastShare) now.leastShare = share;
        if (share > now.mostShare) now.mostShare = share;
        if (speed > now.top) now.top = speed;
        if (now.way > 0 ? mm > now.end : mm < now.end) now.end = mm;

        Plan wanted;
        portENTER_CRITICAL(&mux);
        wanted = plan;
        const bool fresh = wanted.id != planId;
        const float target = now.way > 0 ? mostAsked : leastAsked;
        portEXIT_CRITICAL(&mux);
        if (fresh) {
            planId = wanted.id;
            outs = hits = 0;
        }
        const float fence = fenceMm.load();
        if (std::isfinite(fence) && mm > fence && !fenced.exchange(true)) {
            // As a stop from an app, without the page: nothing moves again
            // before a new home.
            stepper->forceStop();
            disarmMotorSafety();
            calibration.isHomed = false;
            driveGuard::benchVolts(NAN);
        }
        if (now.way > 0 && std::isfinite(wanted.volts) && !std::isfinite(now.hitAt) && sinceHit < 0) {
            const bool series = wanted.every != 0;
            // 15, 25 … 95 % of the way.
            const float at = series ? now.from + (target - now.from) * (0.15f + 0.1f * (hits % 9)) : wanted.at;
            if ((!series || (outs % wanted.every == 0 && hits < wanted.count)) && std::isfinite(at) && last < at &&
                mm >= at) {
                now.old = wanted.old;
                oldNow = wanted.old;
                driveGuard::benchVolts(wanted.volts);
                now.hitAt = mm;
                now.hitEnd = target;
                sinceHit = 0;
                ++hits;
                if (!series) {
                    portENTER_CRITICAL(&mux);
                    plan.volts = NAN;
                    portEXIT_CRITICAL(&mux);
                }
            }
        }
        const float back = now.way > 0 ? now.end - mm : mm - now.end;
        if (back < turnedMm) continue;

        // It has turned round.
        oldNow = false;
        if (now.way > 0) ++outs;
        if (sinceHit >= 0 && ++sinceHit > 2) {
            // The peak lasted for this way, the way back and one more: over.
            driveGuard::benchVolts(NAN);
            driveGuard::benchReset();
            sinceHit = -1;
        }
        now.number = ++number;
        now.atMs = ms;
        now.target = target;
        portENTER_CRITICAL(&mux);
        now.asks = asks;
        asks = 0;
        (now.way > 0 ? mostAsked : leastAsked) = NAN;
        portEXIT_CRITICAL(&mux);
        over = now;
        waiting = true;
        waitUntil = ms + carriageLateMs;
        const float end = now.end;
        const int way = now.way;
        (way > 0 ? carriageLeast : carriageMost) = NAN;   // for the way that begins
        now = Leg();
        now.way = -way;
        now.from = end;
        now.end = mm;
    }
}

int hundredths(float mm) { return std::isfinite(mm) ? static_cast<int>(std::lround(mm * 100)) : -99999; }

void change(const Plan &wanted) {
    portENTER_CRITICAL(&mux);
    const unsigned id = plan.id + 1;
    plan = wanted;
    plan.id = id;
    portEXIT_CRITICAL(&mux);
}
}  // namespace

bool oldRule() { return oldNow.load(); }

void asked(int32_t target) {
    if (!watching.load()) return;
    const float mm = axisOf(stepperFrame) * static_cast<float>(target) / stepsPerMm;
    portENTER_CRITICAL(&mux);
    if (!(mm <= mostAsked)) mostAsked = mm;
    if (!(mm >= leastAsked)) leastAsked = mm;
    ++asks;
    portEXIT_CRITICAL(&mux);
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "brake", 5) != 0 || (command[5] != '\0' && command[5] != ' ')) return false;
    const char *rest = command + 5;
    while (*rest == ' ') ++rest;
    float volts = 0, at = 0;
    unsigned every = 0, count = 0;
    if (strcmp(rest, "watch") == 0) {
        if (task == nullptr && xTaskCreatePinnedToCore(look, "bench-brake", 4096, nullptr, 6, &task, 1) != pdPASS) {
            Serial.println("RAD_BRAKE_ERROR no memory");
            return true;
        }
        longestGapUs = 0;
        watching = true;
        Serial.println("RAD_BRAKE_WATCH 1");
    } else if (strcmp(rest, "rest") == 0) {
        watching = false;
        oldNow = false;
        change(Plan());
        driveGuard::benchVolts(NAN);
        driveGuard::benchReset();
        Serial.printf("RAD_BRAKE_WATCH 0 %lu\n", static_cast<unsigned long>(longestGapUs.load()));
    } else if (strcmp(rest, "none") == 0) {
        change(Plan());
        Serial.println("RAD_BRAKE_PLAN none");
    } else if (sscanf(rest, "fence %f", &at) == 1 && at > 0 && at < 150) {
        fenceMm = at;
        fenced = false;
        Serial.printf("RAD_BRAKE_FENCE %d\n", hundredths(at));
    } else if ((sscanf(rest, "hit %f %f", &volts, &at) == 2 || sscanf(rest, "old %f %f", &volts, &at) == 2) &&
               volts > 0 && volts < 60 && at > 0) {
        Plan wanted;
        wanted.volts = volts;
        wanted.at = at;
        wanted.old = rest[0] == 'o';
        // The old rule only where the carriage has room, behind a fence.
        if (wanted.old && !(fenceMm.load() > at)) {
            Serial.println("RAD_BRAKE_ERROR no fence");
            return true;
        }
        change(wanted);
        Serial.printf("RAD_BRAKE_PLAN %s %d %d\n", wanted.old ? "old" : "new", hundredths(volts), hundredths(at));
    } else if (sscanf(rest, "series %f %u %u", &volts, &every, &count) == 3 && volts > 0 && volts < 60 && every >= 3 &&
               count > 0) {
        Plan wanted;
        wanted.volts = volts;
        wanted.every = every;
        wanted.count = count;
        change(wanted);
        Serial.printf("RAD_BRAKE_PLAN series %d %u %u\n", hundredths(volts), every, count);
    } else {
        Serial.println("RAD_BRAKE_ERROR unknown");
    }
    return true;
}

void consolePoll() {
    static bool announced = false, told = false;
    if (!announced) {
        announced = true;
        Serial.println("RAD_BRAKE_BENCH pretended supply peaks: a bench build, never a release");
        Serial.println("RAD_BRAKE_COLUMNS ms,number,way,from,target,end,carriage,share least,share most,top mm/s,asks,peak at,its target,old");
    }
    if (fenced.load() && !told) Serial.println("RAD_BRAKE_FENCED stopped");
    told = fenced.load();
    for (unsigned lines = 0; lines < 4; ++lines) {
        Leg leg;
        portENTER_CRITICAL(&mux);
        const bool any = printed != written;
        if (written - printed > kept) printed = written - kept;
        if (any) leg = legs[printed++ % kept];
        portEXIT_CRITICAL(&mux);
        if (!any) return;
        Serial.printf("BRAKE,%lu,%lu,%d,%d,%d,%d,%d,%d,%d,%d,%u,%d,%d,%d\n", static_cast<unsigned long>(leg.atMs),
                      static_cast<unsigned long>(leg.number), leg.way, hundredths(leg.from), hundredths(leg.target),
                      hundredths(leg.end), hundredths(leg.carriage), hundredths(leg.leastShare), hundredths(leg.mostShare),
                      static_cast<int>(std::lround(leg.top)), leg.asks, hundredths(leg.hitAt), hundredths(leg.hitEnd),
                      leg.old ? 1 : 0);
    }
}
}  // namespace bench_brake
