// BENCH ONLY, never part of a release or a pull request.
#include "serialKnob.h"

#include <Arduino.h>
#include <cstdlib>
#include <cstring>

#include "panelBus.h"
#include "serial_knob_logic.h"

namespace serial_knob {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Turn turn;  // under mux

// Console task only.
bool announced = false, toldNobody = false;

Turn current() {
    portENTER_CRITICAL(&mux);
    const Turn copy = turn;
    portEXIT_CRITICAL(&mux);
    return copy;
}

void tell() {
    const uint32_t now = millis();
    const Turn knob = current();
    Serial.printf("RAD_KNOB %d %d\n", knob.holds(now) ? 1 : 0, static_cast<int>(knob.percentAt(now) + 0.5f));
}

}  // namespace

int raw() {
    const Turn knob = current();
    const uint32_t now = millis();
    if (!knob.holds(now)) return -1;
    return static_cast<int>(knob.percentAt(now) * 40.95f + 0.5f);
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "knob", 4) != 0 || (command[4] != '\0' && command[4] != ' ')) return false;
    const char *rest = command + 4;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        tell();
        return true;
    }
    if (strcmp(rest, "alive") == 0) {
        portENTER_CRITICAL(&mux);
        turn.word(millis());
        portEXIT_CRITICAL(&mux);
        return true;
    }
    char *end = nullptr;
    const long percent = strtol(rest, &end, 10);
    if (end == rest || *end != '\0' || percent < 0 || percent > Turn::highest) {
        Serial.println("RAD_KNOB_ERROR");
        return true;
    }
    portENTER_CRITICAL(&mux);
    turn.to(percent, millis());
    portEXIT_CRITICAL(&mux);
    toldNobody = false;
    Serial.printf("RAD_KNOB_TURN %d\n", static_cast<int>(percent));
    Serial.printf("RAD_KNOB_SCREEN missing=%d answers=%u\n", panelBus::missing() ? 1 : 0,
                  static_cast<unsigned>(panelBus::answers()));
    return true;
}

void consolePoll() {
    if (!announced) {
        announced = true;
        Serial.println("RAD_KNOB_BENCH the speed knob can be turned over USB: a bench build, never a release");
    }
    if (!toldNobody && current().left(millis())) {
        toldNobody = true;
        Serial.println("RAD_KNOB_NOBODY back to zero");
    }
}

}  // namespace serial_knob
