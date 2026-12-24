// BENCH ONLY, never part of a release or a pull request: plays the app's part
// in the emulator, which has no Bluetooth link. The scenario turns the knob.
#include "benchPlay.h"

#include <Arduino.h>

#include "ossm/OSSM.h"
#include "ossm/state/ble.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/board.h"
#include "services/knobLimit.h"
#include "services/panelBus.h"

namespace sml = boost::sml;
using namespace sml;

namespace {
void say(const char *what, uint32_t since) {
    Serial.printf("BENCH_PLAY %s t=%u knob=%d asked=%d speed=%d held=%d missing=%d answers=%u\n", what,
                  static_cast<unsigned>(millis() - since), static_cast<int>(pollSpeedKnobPercent() + 0.5f),
                  static_cast<int>(settings.speedBLE.value_or(-1)), static_cast<int>(settings.speed + 0.5f),
                  knobLimit::handHolds() ? 1 : 0, panelBus::missing() ? 1 : 0, static_cast<unsigned>(panelBus::answers()));
}

void play(void *) {
    while (stateMachine == nullptr || !stateMachine->is("menu.idle"_s)) vTaskDelay(pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(1500));
    bleState.hasActiveConnection = true;
    USE_SPEED_KNOB_AS_LIMIT = false;
    ossm->ble_click("go:strokeEngine");
    for (int waited = 0; waited < 100 && !stateMachine->is("strokeEngine.idle"_s); ++waited) vTaskDelay(pdMS_TO_TICKS(100));
    const uint32_t since = millis();
    for (const char *word : {"set:pattern:0", "set:depth:50", "set:stroke:40", "set:sensation:50", "set:speed:20"}) ossm->ble_click(word);
    say("speed20", since);
    struct Word { uint32_t at; const char *text; };
    const Word words[] = {{9000, "set:speed:30"}, {19500, "set:speed:30"}, {30000, "set:speed:20"}, {33500, "set:speed:0"}, {34500, "go:menu"}};
    size_t next = 0;
    while (next < sizeof(words) / sizeof(words[0])) {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (millis() - since >= words[next].at) {
            USE_SPEED_KNOB_AS_LIMIT = false;
            ossm->ble_click(words[next].text);
            say(words[next].text, since);
            ++next;
            continue;
        }
        say("look", since);
    }
    Serial.println("BENCH_PLAY end");
    vTaskDelete(nullptr);
}
}  // namespace

void benchPlayStart() { xTaskCreatePinnedToCore(play, "benchPlay", 6144, nullptr, 1, nullptr, 0); }
