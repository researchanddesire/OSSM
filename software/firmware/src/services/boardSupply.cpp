#include "services/boardSupply.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>

#include "constants/Pins.h"
#include "motor_supply.h"

namespace boardSupply {
namespace {

constexpr uint32_t pollMs = 5000;
constexpr float dividerRatio = 40.0f;  // 39k over 1k
constexpr int samples = 16;

std::atomic<float> lastVolts{NAN};
std::atomic<bool> lastLow{false};
std::atomic<bool> dismissed{false};
uint32_t readAtMs = 0;
bool everRead = false;

void readNow() {
    if (Pins::Driver::supplySensePin < 0) return;
    uint32_t sumMv = 0;
    for (int i = 0; i < samples; ++i) sumMv += analogReadMilliVolts(Pins::Driver::supplySensePin);
    const float volts =
        motor_supply::boardReading(dividerRatio * static_cast<float>(sumMv) / samples / 1000.0f);
    const bool isLow = volts < lowVolts;  // never for NAN
    lastVolts.store(volts);
    const bool wasLow = lastLow.exchange(isLow);
    if (!everRead || isLow != wasLow) {
        if (isLow)
            Serial.printf("BOARD_SUPPLY low volts=%.1f limit=%.0f: plug in the DC supply or use a "
                          "USB-C PD adapter\n", volts, lowVolts);
        else
            Serial.printf("BOARD_SUPPLY %s volts=%.1f\n", std::isnan(volts) ? "none" : "ok", volts);
        // A later drop warns again.
        if (!isLow) dismissed.store(false);
    }
    everRead = true;
    readAtMs = millis();
}

}  // namespace

void begin() { readNow(); }

bool checkNow() {
    readNow();
    return lastLow.load();
}

bool poll() {
    if (static_cast<uint32_t>(millis() - readAtMs) < pollMs) return false;
    readNow();
    return Pins::Driver::supplySensePin >= 0;
}

float volts() { return lastVolts.load(); }

bool low() { return lastLow.load(); }

bool warningShown() { return lastLow.load() && !dismissed.load(); }

void dismiss() { dismissed.store(true); }

}  // namespace boardSupply
