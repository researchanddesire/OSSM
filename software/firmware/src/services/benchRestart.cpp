// BENCH ONLY, never part of a release or a pull request.
#include "benchRestart.h"

#include <Arduino.h>

#include <atomic>
#include <cstdlib>
#include <cstring>

#include "constants/Config.h"
#include "ossm/state/state.h"
#include "services/stepper.h"

namespace sml = boost::sml;
using namespace sml;

namespace bench_restart {
namespace {

constexpr uint32_t pressMs = 150;
// The bench crashes a stroke of 20 mm/s at most.
constexpr uint32_t highestMmS = 25;

std::atomic<uint32_t> downSince{0};  // 0: nobody presses

}  // namespace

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
        const uint32_t now = millis();
        downSince = now == 0 ? 1 : now;
        Serial.println("RAD_BENCH_PRESS down");
        return true;
    }
    return false;
}

bool pressed() {
    const uint32_t since = downSince.load();
    if (since == 0) return false;
    if (millis() - since < pressMs) return true;
    downSince = 0;
    return false;
}

}  // namespace bench_restart
