#pragma once

// Bench only, never merged. What the packets do that the Wi-Fi driver keeps for
// the firmware, and the hand of a person at the machine, over USB:
//   rig wifi               the numbers the driver runs with
//   rig net                what the packets did since the last time, and who ran
//                          while one of them waited longer than 2 ms
//   rig list               goes through what Bluetooth keeps in flash, only looks
//   rig port on | off      takes the test packets, so that the OSSM answers none
//   rig hold <ms>          the network's task does nothing for that long
//   rig watch <ms>         a line about the memory that often, 0 ends it
//   rig ask                a message of its own back from the broker
//   rig from [<piece>]     the address of a file, piece by piece; alone it
//                          begins again
//   rig load               reads that file, as an update does, and throws it away
//   rig press click | double | long      the button, on its own task
//   rig turn <n>           the knob, n steps (-n: the other way)
//   rig deaf <ms>          the motor's readings count as old for that long
//   rig stacks             what three stacks have never used
// Every line starts with RAD_BENCH_RIG.
#include <OneButton.h>
#include <esp_attr.h>
#include <esp_timer.h>
#include <mqtt_client.h>

bool benchRigCommand(const char *command);
void benchRigPoll();  // from the loop that listens on USB, every 20 ms
void benchRigRegister(esp_mqtt_client_handle_t client);

extern volatile uint32_t benchRigDeafFrom, benchRigDeafMs;
// In front of the motor's own look at its readings, every 5 ms.
__attribute__((always_inline)) inline bool benchRigDeaf() {
    return benchRigDeafMs != 0 &&
           static_cast<uint32_t>(esp_timer_get_time() / 1000) - benchRigDeafFrom < benchRigDeafMs;
}

extern volatile uint32_t benchRigPressAt;
extern volatile uint8_t benchRigPress;   // 0 none, 1 click, 2 double, 3 long
// Built into the button's own loop: it adds nothing to that stack.
__attribute__((always_inline)) inline void benchRigTick(OneButton &button) {
    if (benchRigPress == 0) return button.tick();
    const uint32_t ms = static_cast<uint32_t>(esp_timer_get_time() / 1000) - benchRigPressAt;
    const uint8_t kind = benchRigPress;
    if (ms > (kind == 3 ? 1400u : kind == 2 ? 350u : 120u)) benchRigPress = 0;
    button.tick(kind == 3 ? ms < 1300 : ms < 100 || (kind == 2 && ms >= 200 && ms < 300));
}
