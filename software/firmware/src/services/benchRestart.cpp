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
