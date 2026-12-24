// BENCH ONLY, never part of a release or a pull request.
//
// The hand of a person at the OSSM itself, over USB serial, for the test of what
// a remote says about it:
//   own where                    the state, and what is pretended
//   own press | double | hold    the OSSM's own button
//   own menu                     back to its menu, still homed
//   own home                     in its menu: homes
//   own pick <mode or page>      in its menu: turns to that entry and presses
//   own knob <0..100> | off      where its speed knob stands
//   own set <setting> <0..100>   what an app sets
//   own turn <steps>             its own dial, from where it is
//   own deaf on | off            a remote's request for a mode goes nowhere
//   own belt on | off            a home says that its belt slipped
//   own fail on | off            a home doesn't find its far stop: it ends after
//                                62 mm on the way there and goes back
// Each answers with one line: RAD_OWN {...}. A motor that is too hot and an alarm
// of the servo come from `guard sim ...` (driveGuard.cpp).
#include "services/ownHand.h"

#include <Arduino.h>

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "constants/Menu.h"
#include "ossm/Events.h"
#include "ossm/OSSM.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "services/encoder.h"

namespace sml = boost::sml;
using namespace sml;

namespace own_hand {
namespace {

constexpr int notPretended = -1;
constexpr uint32_t shortPassMs = 2500;  // at 25 mm/s: 62 mm of a rail of 180 mm

std::atomic<int> knobAt{notPretended};
std::atomic<bool> isDeaf{false}, slips{false}, fails{false};

struct Entry {
    const char *name;
    Menu option;
};
constexpr Entry entries[] = {
    {"strokeEngine", Menu::StrokeEngine}, {"simplePenetration", Menu::SimplePenetration},
    {"warmUp", Menu::WarmUp},             {"streaming", Menu::Streaming},
    {"help", Menu::Help},
};

void where(bool taken) {
    String state = "starting";
    if (stateMachine != nullptr) OSSM::writeStateName(state);
    Serial.printf("RAD_OWN {\"state\":\"%s\",\"homed\":%s,\"knob\":%d,\"deaf\":%s,\"belt\":%s,\"fail\":%s,\"taken\":%s}\n",
                  state.c_str(), calibration.isHomed ? "true" : "false", knobAt.load(), isDeaf ? "true" : "false",
                  slips ? "true" : "false", fails ? "true" : "false", taken ? "true" : "false");
}

const char *after(const char *text, const char *word) {
    const size_t length = strlen(word);
    if (strncmp(text, word, length) != 0) return nullptr;
    if (text[length] == '\0') return "";
    return text[length] == ' ' ? text + length + 1 : nullptr;
}

bool flag(const char *text, const char *word, std::atomic<bool> &value) {
    const char *rest = after(text, word);
    if (rest == nullptr) return false;
    value = strcmp(rest, "on") == 0;
    where(true);
    return true;
}

bool pick(const char *name) {
    for (const Entry &entry : entries) {
        if (strcmp(entry.name, name) == 0) return stateMachine->is("menu.idle"_s) && pressMenuEntryForRemote(entry.option);
    }
    return false;
}

// As an app does it: the same text, without the name of a mode or a page.
bool set(const char *text) {
    for (const char *name : {"depth ", "stroke ", "sensation ", "speed "}) {
        const size_t length = strlen(name);
        if (strncmp(text, name, length) != 0) continue;
        const int value = atoi(text + length);
        if (value < 0 || value > 100) return false;
        ossm->ble_click("set:" + String(name).substring(0, length - 1) + ":" + String(value));
        return true;
    }
    return false;
}

}  // namespace

bool consoleCommand(const char *command) {
    const char *text = after(command, "own");
    if (text == nullptr) return false;
    if (stateMachine == nullptr || strcmp(text, "where") == 0) {
        where(false);
        return true;
    }
    if (flag(text, "deaf", isDeaf) || flag(text, "belt", slips) || flag(text, "fail", fails)) return true;
    bool taken = false;
    if (strcmp(text, "press") == 0) taken = stateMachine->process_event(ButtonPress{});
    else if (strcmp(text, "double") == 0) taken = stateMachine->process_event(DoublePress{});
    else if (strcmp(text, "hold") == 0) taken = stateMachine->process_event(LongPress{});
    else if (strcmp(text, "menu") == 0) taken = stateMachine->process_event(ReturnToMenu{});
    else if (strcmp(text, "home") == 0) taken = stateMachine->is("menu.idle"_s) && stateMachine->process_event(Home{});
    else if (const char *name = after(text, "pick")) taken = pick(name);
    else if (const char *what = after(text, "set")) taken = set(what);
    else if (const char *steps = after(text, "turn")) {
        encoder.setEncoderValue(constrain(encoder.readEncoder() + atol(steps), 0L, 100L));
        taken = true;
    }
    else if (const char *place = after(text, "knob")) {
        const int percent = atoi(place);
        knobAt = strcmp(place, "off") == 0 ? notPretended : percent < 0 ? 0 : percent > 100 ? 100 : percent;
        taken = true;
    }
    where(taken);
    return true;
}

bool knob(float &percent) {
    const int at = knobAt.load();
    if (at == notPretended) return false;
    percent = static_cast<float>(at);
    return true;
}

bool deaf(const char *command) {
    return isDeaf && strncmp(command, "go:", 3) == 0 && strcmp(command, "go:menu") != 0;
}

bool beltSlips() { return slips.load(); }

uint32_t passLimitMs(uint32_t usual) { return fails.load() ? shortPassMs : usual; }

}  // namespace own_hand
