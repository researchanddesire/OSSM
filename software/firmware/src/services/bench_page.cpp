#include "services/bench_page.h"

#include <Arduino.h>

#include <atomic>

#include "ossm/state/ble.h"
#include "ossm/state/settings.h"
#include "services/board.h"

namespace {
struct Turn {
    float from = 0, to = 0;
    uint32_t beginsMs = 0, lastsMs = 1;
};
Turn turns[2];
std::atomic<int> turn{-1};  // the one that counts; -1: the real knob
constexpr int most = 4;
constexpr float knobAlone = 30;  // what a scripted knob asks for at most when it sets the speed by itself
volatile int zeros = 0, backs = 0;
volatile int32_t zeroMs[most] = {}, backMs[most] = {};
volatile int zeroKnob[most] = {}, backKnob[most] = {};

bool scripted() { return turn.load() >= 0; }

int32_t since() { return scripted() ? static_cast<int32_t>(millis() - turns[turn.load()].beginsMs) : 0; }

float scriptedNow() {
    if (!scripted()) return 0;
    const Turn &now = turns[turn.load()];
    const int32_t ms = since();
    if (ms <= 0) return now.from;
    if (ms >= static_cast<int32_t>(now.lastsMs)) return now.to;
    return now.from + (now.to - now.from) * ms / now.lastsMs;
}

int tenths(float value) { return lroundf(value * 10); }
}  // namespace

namespace bench_page {
volatile bool repaired = true;

float knob(float real) {
    if (!scripted()) return real;
    const float value = scriptedNow();
    const bool byApp = settings.speedBLE.has_value() && (USE_SPEED_KNOB_AS_LIMIT || wasLastSpeedCommandFromBLE());
    return byApp || value < knobAlone ? value : knobAlone;
}

void speedCame() {
    const int n = zeros;
    if (!scripted() || n >= most) return;
    zeroMs[n] = since();
    zeroKnob[n] = tenths(scriptedNow());
    zeros = n + 1;
}

void turnCounted() {
    const int n = backs;
    if (!scripted() || n >= most || settings.speedBLE.value_or(1) != 0) return;
    backMs[n] = since();
    backKnob[n] = tenths(scriptedNow());
    backs = n + 1;
}

bool command(const char *line) {
    if (strncmp(line, "benchpage", 9) == 0) {
        if (strcmp(line, "benchpage old") == 0) repaired = false;
        else if (strcmp(line, "benchpage new") == 0) repaired = true;
        else if (strcmp(line, "benchpage") != 0) return false;
        Serial.printf("RAD_BENCH page form=%s last=%d ble=%d limit=%d speed=%d knob=%d scripted=%d\n", repaired ? "new" : "old",
                      wasLastSpeedCommandFromBLE() ? 1 : 0, settings.speedBLE.has_value() ? tenths(*settings.speedBLE) : -1,
                      USE_SPEED_KNOB_AS_LIMIT ? 1 : 0, tenths(settings.speed), tenths(settings.speedKnob), scripted() ? 1 : 0);
        return true;
    }
    if (strncmp(line, "benchknob", 9) != 0) return false;
    unsigned from = 0, to = 0, lasts = 0, begins = 0;
    if (strcmp(line, "benchknob off") == 0) {
        turn = -1;
    } else if (sscanf(line, "benchknob %u %u %u %u", &from, &to, &lasts, &begins) == 4) {
        if (from > 100 || to > 100 || lasts < 1 || lasts > 5000 || begins > 5000) return false;
        const int next = turn.load() == 0 ? 1 : 0;
        turns[next].from = from;
        turns[next].to = to;
        turns[next].lastsMs = lasts;
        turns[next].beginsMs = millis() + begins;
        zeros = backs = 0;
        turn = next;
    } else if (strcmp(line, "benchknob") != 0) {
        return false;
    }
    Serial.printf("RAD_BENCH knob scripted=%d at=%ld value=%d zeros=%d ms=%ld,%ld,%ld,%ld on=%d,%d,%d,%d backs=%d back_ms=%ld,%ld,%ld,%ld\n",
                  scripted() ? 1 : 0, long(since()), tenths(scriptedNow()), zeros, long(zeroMs[0]), long(zeroMs[1]), long(zeroMs[2]), long(zeroMs[3]),
                  zeroKnob[0], zeroKnob[1], zeroKnob[2], zeroKnob[3], backs, long(backMs[0]), long(backMs[1]), long(backMs[2]), long(backMs[3]));
    return true;
}
}  // namespace bench_page
