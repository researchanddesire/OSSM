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

__attribute__((noinline)) void benchBeltAsked(int round) {
    Serial.printf("RAD_BENCH_BELT round %d state %s homed %d\n", round, stateName(), calibration.isHomed);
}

void benchBeltDemo() {
    xTaskCreatePinnedToCore([](void *) {
        while (!in("menu.idle")) vTaskDelay(pdMS_TO_TICKS(100));
        vTaskDelay(pdMS_TO_TICKS(1500));
        pressMenuEntryForRemote(Menu::TensionTestSimple);
        vTaskDelay(pdMS_TO_TICKS(2000));
        benchBeltAsked(-2);
        belt_tension_test::pretendSlip();
        vTaskDelay(pdMS_TO_TICKS(1000));
        benchBeltLinkLost();
        vTaskDelay(pdMS_TO_TICKS(500));
        benchBeltAsked(-1);
        for (int round = 0; round < 5 && in("menu.beltSlipped"); ++round) {
            vTaskDelay(pdMS_TO_TICKS(10000));
            for (const char *text : {"go:menu", "go:strokeEngine", "go:simplePenetration", "go:streaming", "go:warmUp",
                                     "go:pairing", "go:update", "set:speed:50"})
                ossm->ble_click(text);
            stateMachine->process_event(ButtonPress{});
            stateMachine->process_event(DoublePress{});
            stateMachine->process_event(LongPress{});
            stateMachine->process_event(ReturnToMenu{});
            benchBeltAsked(round);
        }
        ossm->ble_click("set:speed:0");
        vTaskDelete(nullptr);
    }, "benchBelt", 8192, nullptr, 1, nullptr, 0);
}
