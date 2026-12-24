#include "knobLimit.h"

#include <Arduino.h>

#include <optional>

#include "constants/Pins.h"
#include "knob_limit.h"
#include "ossm/state/ble.h"
#include "ossm/state/settings.h"
#include "services/board.h"
#include "services/panelBus.h"

namespace knobLimit {
namespace {
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
knob_limit::HandOnKnob hand;  // under mux: play pages, button and Bluetooth

bool handHolds() {
    portENTER_CRITICAL(&mux);
    const bool holds = hand.holds();
    portEXIT_CRITICAL(&mux);
    return holds;
}
}  // namespace

bool limits() { return USE_SPEED_KNOB_AS_LIMIT || handHolds(); }

float speed(float knobPercent) {
    knob_limit::SpeedSources from{
        .knob = knobPercent,
        .asked = settings.speedBLE,
        .capped = USE_SPEED_KNOB_AS_LIMIT,
        .heldLevel = std::nullopt,
        .controllerSpokeLast = wasLastSpeedCommandFromBLE(),
    };
    if (!Pins::Remote::hasSpeedKnob) return knob_limit::machineSpeed(from);
    const knob_limit::HandOnKnob::Reading reading{
        .percent = knobPercent,
        .screenAnswers = panelBus::answers(),
        .screenMissing = panelBus::missing(),
        .controllerAlone = !from.capped && from.asked.has_value(),
        .controllerConnected = hasActiveBLE(),
    };
    const uint32_t now = millis();
    portENTER_CRITICAL(&mux);
    const bool before = hand.holds();
    hand.read(reading, now);
    const bool holds = hand.holds();
    if (holds) from.heldLevel = hand.level();
    portEXIT_CRITICAL(&mux);
    if (holds != before) Serial.printf("RAD_KNOB_LIMIT held=%d knob=%.1f\n", holds ? 1 : 0, knobPercent);
    return knob_limit::machineSpeed(from);
}

bool holdsControllerBack() { return settings.speedBLE.value_or(0) > 0 && handHolds(); }

bool opensAtControllerZero() {
    return knob_limit::opensAtControllerZero(USE_SPEED_KNOB_AS_LIMIT, handHolds());
}

void startedAtMachine() {
    portENTER_CRITICAL(&mux);
    hand.startedAtMachine();
    portEXIT_CRITICAL(&mux);
}

}  // namespace knobLimit
