// BENCH ONLY, never part of a release or a pull request.
#include "benchRestart.h"

#include <Arduino.h>

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "constants/Config.h"
#include "ossm/streaming/drawn_pattern.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/state/state.h"
#include "services/stepper.h"

namespace sml = boost::sml;
using namespace sml;

namespace bench_restart {
namespace {

constexpr uint32_t pressMs = 150;
constexpr uint32_t gapMs = 125;  // between the two of a double press
// The drawing that the bench's apps play, 4 s long.
constexpr char curve[] = "000023287530cb20ffffea60c350dac0ffffcb208ca05dc0753046501b5805dc";
constexpr uint32_t curveMs = 4000;
// The bench crashes a stroke of 20 mm/s at most.
constexpr uint32_t highestMmS = 25;

std::atomic<uint32_t> downSince{0};  // 0: nobody presses
std::atomic<bool> twice{false};
std::atomic<bool> drawingAsked{false};

void down(bool again) {
    const uint32_t now = millis();
    twice = again;
    downSince = now == 0 ? 1 : now;
}

std::atomic<uint32_t> began[parts];  // 0: not in this start

}  // namespace

void begins(Part part) {
    uint32_t never = 0;
    began[part].compare_exchange_strong(never, millis());
}

void reportStart(bool hat) {
    Serial.printf("\nRAD_BENCH_START machine=%lu home=%lu motor=%lu bluetooth=%lu wifi=%lu radios=%lu hat=%d\n",
                  static_cast<unsigned long>(began[Machine].load()), static_cast<unsigned long>(began[Home].load()),
                  static_cast<unsigned long>(began[Motor].load()), static_cast<unsigned long>(began[Bluetooth].load()),
                  static_cast<unsigned long>(began[WiFi].load()), static_cast<unsigned long>(began[Radios].load()), hat ? 1 : 0);
}

bool consoleCommand(const char *command) {
    if (strcmp(command, "crash") == 0) {
        const uint32_t mmS = stepper == nullptr ? 0
            : static_cast<uint32_t>(stepper->runningSpeedInMilliHz() / 1000 / (1_mm));
        if (mmS > highestMmS) {
            Serial.printf("RAD_BENCH_CRASH refused at %lu mm/s\n", static_cast<unsigned long>(mmS));
            return true;
        }
        Serial.printf("RAD_BENCH_CRASH now at %lu mm/s\n", static_cast<unsigned long>(mmS));
        Serial.flush();
        abort();
    }
    if (strcmp(command, "press") == 0) {
        if (stateMachine == nullptr || !stateMachine->is("menu.restarted"_s)) {
            Serial.println("RAD_BENCH_PRESS refused: the page does not wait for the button");
            return true;
        }
        down(false);
        Serial.println("RAD_BENCH_PRESS down");
        return true;
    }
    if (strcmp(command, "double") == 0) {
        if (stateMachine == nullptr || !stateMachine->is("streaming.idle"_s) || streaming::drawnPatternActive()) {
            Serial.println("RAD_BENCH_DOUBLE refused: only in Streaming, while no drawing plays");
            return true;
        }
        drawingAsked = true;
        down(true);
        Serial.println("RAD_BENCH_DOUBLE down");
        return true;
    }
    return false;
}

bool pressed() {
    const uint32_t since = downSince.load();
    if (since == 0) return false;
    const uint32_t gone = millis() - since;
    if (gone < pressMs) return true;
    if (twice) {
        if (gone < pressMs + gapMs) return false;
        if (gone < 2 * pressMs + gapMs) return true;
    }
    downSince = 0;
    return false;
}

bool drawing(streaming::SavedPattern &out) {
    if (!drawingAsked.exchange(false)) return false;
    static_assert(sizeof(curve) - 1 == 16 * 4);
    out.version = static_cast<uint32_t>(drawn_pattern::SampleFormat::Q16);
    out.periodMs = curveMs;
    out.length = sizeof(curve) - 1;
    memcpy(out.samples, curve, out.length);
    return true;
}

}  // namespace bench_restart
