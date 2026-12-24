// A crash or a restart must end the motor's movement at once.
//
// The step pulses come from a timer that runs by itself: only an interrupt
// changes its speed or stops it. A firmware that has crashed answers no
// interrupts, and the SDK's restart resets the processor but neither the timer
// nor the pins. So the motor ran on at its last speed until initStepper() set
// the timer up again, more than a second later.
//
// Now the first thing on every way into a restart is to take the step pin away
// from the timer and to hold it low, whatever makes the pulses. The motor
// stays switched on and holds its place. initStepper() stops the timer before
// it gives it the pin back.
//
// The linker puts these functions in front of the SDK's (the --wrap flags in
// firmware_build_metadata.py; without them no image links). They run with
// interrupts off, perhaps without the flash cache and while the other core
// still works. Keep them in internal RAM, with register writes only: no locks,
// no logs, no calls to functions in flash.

#include <esp_attr.h>
#include <soc/gpio_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/soc.h>

#include "constants/Pins.h"

namespace {

constexpr int stepPin = Pins::Driver::motorStepPin;
static_assert(stepPin >= 0 && stepPin < 32,
              "Pins from 32 on are switched by other registers");

FORCE_INLINE_ATTR void holdStepPinLow() {
    REG_WRITE(GPIO_OUT_W1TC_REG, BIT(stepPin));
    REG_WRITE(GPIO_ENABLE_W1TS_REG, BIT(stepPin));
    REG_WRITE(GPIO_FUNC0_OUT_SEL_CFG_REG + 4 * stepPin, SIG_GPIO_OUT_IDX);
}

}  // namespace

extern "C" {

void __real_panicHandler(void *frame);
void __real_xt_unhandled_exception(void *frame);
void __real_esp_restart_noos() __attribute__((noreturn));

// Watchdogs, errors of the flash cache, a crash inside a crash.
void IRAM_ATTR __wrap_panicHandler(void *frame) {
    holdStepPinLow();
    __real_panicHandler(frame);
}

// Every other crash: invalid access, abort(), failed assert, full stack.
void IRAM_ATTR __wrap_xt_unhandled_exception(void *frame) {
    holdStepPinLow();
    __real_xt_unhandled_exception(frame);
}

// The end of every crash, of a planned restart and of a low supply voltage.
void IRAM_ATTR __wrap_esp_restart_noos() {
    holdStepPinLow();
    __real_esp_restart_noos();
}

}  // extern "C"

namespace {

// Does nothing. No code calls the functions above by name, so a build that has
// lost the --wrap flags would drop them without a word, and with them the crash
// stop. Because of these three references it does not link.
__attribute__((constructor)) void needWrapFlags() {
    asm volatile("" : : "r"(__real_panicHandler),
                 "r"(__real_xt_unhandled_exception),
                 "r"(__real_esp_restart_noos));
}

}  // namespace
