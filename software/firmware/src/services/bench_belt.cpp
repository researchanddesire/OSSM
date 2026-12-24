#include "bench_belt.h"

#include <Arduino.h>

#include <atomic>
#include <cstring>

#include "ossm/Events.h"
#include "ossm/OSSM.h"
#include "ossm/belt_tension/belt_tension.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "services/board.h"

namespace {

enum Wish : int { None, Open, Slip, Hold, Away, Click, Count };
const char *const words[Count] = {"", "open", "slip", "hold", "away", "click"};
std::atomic<int> wish{None};
std::atomic<int> last{None};
std::atomic<bool> lastDone{false};

const char *stateName() {
    const char *name = "";
    stateMachine->visit_current_states([&name](auto state) { name = state.c_str(); });
    return name;
}

bool in(const char *name) { return strcmp(stateName(), name) == 0; }

bool carryOut(int asked) {
    switch (asked) {
        case Open: return calibration.isHomed && in("menu.idle") && pressMenuEntryForRemote(Menu::TensionTestSimple);
        case Slip:
            if (!in("beltTension.idle")) return false;
            belt_tension_test::pretendSlip();
            return true;
        case Hold: return in("beltTension.idle") && stateMachine->process_event(LongPress{});
        case Away: return in("menu.beltSlipped") && stateMachine->process_event(LongPress{});
        // Never in the test itself: there a press runs the carriage into the stop.
        case Click: return in("menu.beltSlipped") && stateMachine->process_event(ButtonPress{});
        default: return false;
    }
}

}  // namespace

void benchBeltButton() {
    const int asked = wish.load();
    if (asked == None) return;
    lastDone = carryOut(asked);
    last = asked;
    wish = None;
}

bool benchBeltCommand(const char *command) {
    if (strncmp(command, "benchbelt", 9) != 0 || (command[9] != 0 && command[9] != ' ')) return false;
    if (command[9] == ' ')
        for (int i = Open; i < Count; ++i)
            if (strcmp(command + 10, words[i]) == 0) wish = i;
    for (int i = 0; i < 100 && wish != None; ++i) vTaskDelay(pdMS_TO_TICKS(10));
    Serial.printf("RAD_BENCH_BELT {\"state\":\"%s\",\"homed\":%s,\"slipped\":%s,\"last\":\"%s\",\"done\":%s}\n", stateName(),
                  calibration.isHomed ? "true" : "false", belt_tension_test::beltSlippedThisSession() ? "true" : "false",
                  words[last.load()], lastDone ? "true" : "false");
    return true;
}

// A name of its own, so that the emulator can wait for this moment.
__attribute__((noinline)) void benchBeltLinkLost() {
    Serial.println("RAD_BENCH_BELT link lost");
    ossm->ble_click("go:menu");  // what onDisconnect() in nimble.cpp does
}

void benchBeltSay(const char *what) {
    Serial.printf("RAD_BENCH_BELT after %s: state %s homed %d\n", what, stateName(), calibration.isHomed);
    ESP_LOGW("BENCH", "after %s: state %s homed %d slipped %d", what, stateName(), calibration.isHomed,
             belt_tension_test::beltSlippedThisSession());
}

namespace {

void pause(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }
void text(const char *command) { ossm->ble_click(command); }
void readState() { (void)ossm->getCurrentState(); }

// The released RADR 1.0.81, each time it connects (radr main 75bb7f8e).
void remote81(const char *mode) {
    readState();
    USE_SPEED_KNOB_AS_LIMIT = false;
    readState();
    text(mode);
    pause(1750);
    for (int i = 0; i < 3; ++i) {
        readState();
        text(mode);
        pause(500);
    }
    readState();
}

// RADR 1.0.56, which most remotes still have (radr b99d206f).
void remote56() {
    readState();
    USE_SPEED_KNOB_AS_LIMIT = false;
    text("go:strokeEngine");
    pause(250);
    text("go:strokeEngine");
    pause(250);
}

// What must do nothing in the test and on the page after it.
void appMoves() {
    for (const char *request : {
             R"({"op":"target.set","path":"target.home"})",
             R"({"op":"event.emit","path":"event.home"})",
             R"({"op":"target.set","path":"target.strokeEngine"})",
             R"({"op":"target.set","path":"target.simplePenetration"})",
             R"({"op":"target.set","path":"target.streaming"})",
             R"({"op":"target.set","path":"target.warmUp"})",
             R"({"op":"input.emit","path":"button.enter","args":{"event":"click"}})",
             R"({"op":"input.emit","path":"button.enter","args":{"event":"double"}})",
         })
        benchRadBle(request);
    for (const char *command : {"go:strokeEngine", "go:simplePenetration", "go:streaming", "go:warmUp"}) text(command);
    stateMachine->process_event(Home{});
}

// And what must not lead past the page.
void appLeaves() {
    for (const char *request : {
             R"({"op":"target.set","path":"target.update"})",
             R"({"op":"target.set","path":"target.pairing"})",
             R"({"op":"target.set","path":"target.menu"})",
             R"({"op":"event.emit","path":"event.returnToMenu"})",
             R"({"op":"event.emit","path":"event.done"})",
             R"({"op":"event.emit","path":"event.error"})",
             R"({"op":"input.emit","path":"button.enter","args":{"event":"long"}})",
         })
        benchRadBle(request);
    for (const char *command : {"go:menu", "go:pairing", "go:update", "set:speed:50"}) text(command);
}

}  // namespace

void benchBeltDemo() {
    xTaskCreatePinnedToCore([](void *) {
        while (!in("menu.idle")) pause(100);
        pause(1500);
        pressMenuEntryForRemote(Menu::TensionTestSimple);
        pause(2000);
        benchBeltSay("opening the test");
        appMoves();
        benchBeltSay("an app's requests in the test");
        belt_tension_test::pretendSlip();
        pause(1000);
        benchBeltLinkLost();
        pause(500);
        benchBeltSay("the lost link");
        // The code before the repair homes here by itself: nothing more then.
        for (int step = 0; step < 7 && in("menu.beltSlipped"); ++step) {
            pause(step == 0 ? 3000 : 5000);
            switch (step) {
                case 0: remote81("go:strokeEngine"); benchBeltSay("the remote 1.0.81 came back"); break;
                case 1: remote56(); benchBeltSay("the remote 1.0.56 came back"); break;
                case 2: text("go:menu"); remote81("go:simplePenetration"); benchBeltSay("its menu, then Simple Penetration"); break;
                case 3: remote81("go:warmUp"); benchBeltSay("Warm Up Mode"); break;
                case 4: appMoves(); appLeaves(); appMoves(); benchBeltSay("an app's requests"); break;
                case 5: wish = Away; pause(500); benchBeltSay("holding the own knob"); break;
                case 6:
                    benchRadBle(R"({"op":"target.set","path":"target.emergencyStop"})");
                    remote81("go:strokeEngine");
                    benchBeltSay("an emergency stop and the remote again");
                    break;
            }
        }
        text("set:speed:0");
        vTaskDelete(nullptr);
    }, "benchBelt", 8192, nullptr, 1, nullptr, 0);
}
