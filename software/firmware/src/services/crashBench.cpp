// BENCH ONLY, never part of a release or a pull request.
//
// Crashes the firmware on purpose while the stepper runs, and counts the step
// pulses that leave the chip from the crash until the new start sets the
// stepper up again.
//
// Two kinds of image:
//   the plain one   the step pin is the motor's: `crash go` moves the carriage
//                   at a constant low speed, after a homing run
//   CRASH_COUNT_PIN the step pin is a pin that leads nowhere, the motor's own
//                   step pin is held low, and nothing homes: `crash spin`
//                   makes pulses while nothing moves
#include "crashBench.h"

#include <Arduino.h>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <driver/gpio.h>
#include <esp32/rom/gpio.h>
#include <esp_attr.h>
#include <esp_private/esp_clk.h>
#include <esp_system.h>
#include <soc/gpio_sig_map.h>
#include <soc/gpio_struct.h>
#include <soc/mcpwm_struct.h>
#include <soc/pcnt_struct.h>
#include <soc/rtc.h>

#include "constants/Config.h"
#include "constants/Pins.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "services/motorMotion.h"
#include "services/ossmHat.h"
#include "services/restartRest.h"
#include "services/stepper.h"

namespace sml = boost::sml;
using namespace sml;

// Only there in an image with the repair.
extern "C" void __wrap_xt_unhandled_exception(void *frame) __attribute__((weak));

namespace crash_bench {
namespace {

constexpr long lowestMm = 5, endMarginMm = 10, highestSpeed = 30;
constexpr long highestHz = 2000;  // 100 mm/s
constexpr int stepPin = Pins::Driver::motorStepPin;

// Read by the crash handler.
DRAM_ATTR volatile bool handlerHangs = false;

struct Way {
    const char *name;
    BaseType_t core;
};
constexpr Way ways[] = {{"core0", 0}, {"core1", 1}, {"abort", 1}, {"stuck", 1}, {"restart", 1}, {"hang", 1}};
constexpr uint32_t wayCount = sizeof(ways) / sizeof(ways[0]);

// ----- the pulses -----

// Pulse counter 7 counts the rising edges on the step pin itself. The stepper
// library uses counter 0. A restart by software resets neither.
struct Moment {
    uint32_t pulses;   // 16 bits
    uint32_t signal;   // what drives the step pin: 32 the pulse unit's timer, 256 the pin's own register
    uint32_t level;    // the step pin
    uint32_t running;  // the pulse unit's timer counts
    uint64_t ticks;    // the chip's slow clock, which goes on through a restart
};

struct Kept {
    uint32_t magic, way, hz, handled;
    Moment order, handler;
};
constexpr uint32_t keptMagic = 0x4352A5C7;
RTC_NOINIT_ATTR Kept kept;

Moment early, before;
uint32_t byHand = 0;
bool restarted = false;

IRAM_ATTR Moment look() {
    Moment now;
    now.pulses = PCNT.cnt_unit[7].cnt_val;
    now.signal = GPIO.func_out_sel_cfg[stepPin].func_sel;
    now.level = (GPIO.in >> stepPin) & 1;
    const uint32_t first = MCPWM0.timer[0].timer_status.timer_value;
    now.running = 0;
    for (int turn = 0; turn < 3; ++turn) {
        ets_delay_us(3);
        if (MCPWM0.timer[0].timer_status.timer_value != first) now.running = 1;
    }
    now.ticks = rtc_time_get();
    return now;
}

IRAM_ATTR void inHandler() {
    if (kept.magic != keptMagic || kept.handled) return;
    kept.handler = look();
    kept.handled = 1;
}

void startCounter() {
    noInterrupts();
    PCNT.conf_unit[7].conf0.val = 0;  // no filter, no limits, no events
    PCNT.conf_unit[7].conf1.val = 0;
    PCNT.conf_unit[7].conf2.val = 0;
    PCNT.conf_unit[7].conf0.ch0_pos_mode = 1;  // one up for each rising edge
    gpio_matrix_in(stepPin, PCNT_SIG_CH0_IN7_IDX, false);
    *reinterpret_cast<volatile uint32_t *>(GPIO_PIN_MUX_REG[stepPin]) |= FUN_IE;  // the pin can be read
    PCNT.ctrl.cnt_pause_u7 = 0;
    PCNT.ctrl.cnt_rst_u7 = 1;
    PCNT.ctrl.cnt_rst_u7 = 0;
    interrupts();
}

unsigned long usBetween(const Moment &from, const Moment &to) {
    return static_cast<unsigned long>(rtc_time_slowclk_to_us(to.ticks - from.ticks, esp_clk_slowclk_cal_get()));
}

void print(const char *name, const Moment &from, const Moment &at) {
    Serial.printf(",\"%s\":{\"n\":%lu,\"us\":%lu,\"signal\":%lu,\"level\":%lu,\"timer\":%lu}", name,
                  static_cast<unsigned long>((at.pulses - from.pulses) & 0xFFFF), usBetween(from, at),
                  static_cast<unsigned long>(at.signal), static_cast<unsigned long>(at.level),
                  static_cast<unsigned long>(at.running));
}

// What the start before left behind. Pulses are counted from the crash order.
void tellPulses() {
    if (!restarted) return;
    const Moment now = look();
    Serial.printf("RAD_CRASH_PULSES {\"kind\":\"%s\",\"hz\":%lu,\"reason\":%d,\"handled\":%lu",
                  kept.way < wayCount ? ways[kept.way].name : "?", static_cast<unsigned long>(kept.hz),
                  static_cast<int>(esp_reset_reason()), static_cast<unsigned long>(kept.handled));
    if (kept.handled) print("handler", kept.order, kept.handler);
    print("early", kept.order, early);
    print("before", kept.order, before);
    // From here on the counter has been started again by the new start.
    Serial.printf(",\"by_hand\":%lu,\"since_start\":%lu,\"signal_now\":%lu}\n", static_cast<unsigned long>(byHand),
                  static_cast<unsigned long>(now.pulses), static_cast<unsigned long>(now.signal));
    kept.magic = 0;
}

// The last of the shutdown handlers of a planned restart, because it is the first to be registered.
void atShutdown() { inHandler(); }

__attribute__((constructor)) void atStart() {
    if (kept.magic == keptMagic) early = look();
}

// ----- the motor -----

long strokeMm() { return static_cast<long>(calibration.measuredStrokeSteps / (1_mm)); }

bool ready() {
    return stepper != nullptr && calibration.isHomed && stateMachine != nullptr && stateMachine->is("menu.idle"_s);
}

const char *stateName() {
    const char *name = "none";
    if (stateMachine != nullptr) stateMachine->visit_current_states([&name](auto state) { name = state.c_str(); });
    return name;
}

// How far the rod is out of its rest, in mm. The two frames are mirror images, 6 mm apart (services/stepper.cpp).
float outMm() {
    if (stepper == nullptr) return -1;
    const float steps = stepper->getCurrentPosition();
    return (stepperFrame == StepperFrame::Native ? -steps : steps + 6_mm) / (1_mm);
}

float mmPerSecond() { return stepper == nullptr ? 0 : stepper->getSpeedInMilliHz() / 1000.0f / (1_mm); }

void tell(const char *what) {
    const bool there = stepper != nullptr;
    const Moment now = look();
    Serial.printf("RAD_CRASH {\"do\":\"%s\",\"steps\":%ld,\"mhz\":%lu,\"moving\":%s,\"stroke\":%ld,\"ready\":%s,\"ms\":%lu,"
                  "\"pulses\":%lu,\"signal\":%lu,\"hat\":%s,\"state\":\"%s\",\"out\":%.2f,\"homed\":%s,\"rests\":%s,\"reason\":%d}\n",
                  what, there ? static_cast<long>(stepper->getCurrentPosition()) : 0L,
                  there ? static_cast<unsigned long>(stepper->getSpeedInMilliHz()) : 0UL,
                  there && stepper->isRunning() ? "true" : "false", strokeMm(), ready() ? "true" : "false",
                  static_cast<unsigned long>(millis()), static_cast<unsigned long>(now.pulses),
                  static_cast<unsigned long>(now.signal), getOssmHatStatus().discoveryComplete ? "true" : "false", stateName(), outMm(),
                  calibration.isHomed ? "true" : "false", restartRest::waitsForPress() ? "true" : "false",
                  static_cast<int>(esp_reset_reason()));
}

void refuse(const char *why) { Serial.printf("RAD_CRASH_ERROR %s\n", why); }

uint32_t orderedHz = 0;

#ifndef CRASH_COUNT_PIN
void go(const char *rest) {
    char *end = nullptr;
    const long mm = strtol(rest, &end, 10);
    if (end == rest) return refuse("usage");
    const char *second = end;
    const long speed = strtol(second, &end, 10);
    if (end == second || *end != '\0') return refuse("usage");
    if (!ready()) return refuse("not_ready");
    if (mm < lowestMm || mm > strokeMm() - endMarginMm || speed < 1 || speed > highestSpeed) return refuse("range");
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!enableMotorOutputs()) return refuse("motor_off");
    stepper->setAcceleration(200_mm);
    stepper->setSpeedInHz(static_cast<uint32_t>(speed * (1_mm)));
    const auto result = stepper->moveTo(-static_cast<int32_t>(mm * (1_mm)), false);
    if (result != 0) return refuse("move");
    orderedHz = static_cast<uint32_t>(speed * (1_mm));
    tell("go");
}
#else
constexpr int motorsOwnStepPin = 14;
static_assert(stepPin != motorsOwnStepPin, "The pulses of this image must not reach the motor");

// Three pulses by hand, without the stepper: does the counter see this pin?
uint32_t threeByHand() {
    const uint32_t from = PCNT.cnt_unit[7].cnt_val;
    for (int turn = 0; turn < 3; ++turn) {
        GPIO.out_w1ts = 1UL << stepPin;
        ets_delay_us(10);
        GPIO.out_w1tc = 1UL << stepPin;
        ets_delay_us(10);
    }
    return (PCNT.cnt_unit[7].cnt_val - from) & 0xFFFF;
}

void spin(const char *rest) {
    char *end = nullptr;
    const long hz = strtol(rest, &end, 10);
    if (end == rest || *end != '\0' || hz < 1 || hz > highestHz) return refuse("range");
    FastAccelStepper *pulse = getMotorPulseStepper();
    if (pulse == nullptr || !getOssmHatStatus().discoveryComplete) return refuse("not_ready");
    pulse->setAcceleration(20000);
    pulse->setSpeedInHz(static_cast<uint32_t>(hz));
    if (static_cast<int>(pulse->runForward()) != 0) return refuse("move");
    orderedHz = static_cast<uint32_t>(hz);
    tell("spin");
}

// The motor on or off. With the motor on, a pulse that reached it would move the carriage.
void power(const char *rest) {
    if (strcmp(rest, "on") == 0) {
        if (!enableMotorOutputs()) return refuse("motor_off");
        return tell("power on");
    }
    if (strcmp(rest, "off") != 0) return refuse("usage");
    if (stepper != nullptr) stepper->disableOutputs();
    tell("power off");
}
#endif

// The HAT's direction pin hangs on a serial unit that a restart resets: the
// HAT then transmits until the new start, and nobody else can read the bus.
// Taken away from that unit and held low, it stays on "receive".
void quiet() {
    if (!getOssmHatStatus().discoveryComplete || !getOssmHatStatus().passive) return refuse("hat");
    GPIO.out_w1tc = 1UL << Pins::Hat::direction;
    gpio_matrix_out(Pins::Hat::direction, SIG_GPIO_OUT_IDX, false, false);
    tell("quiet");
}

void crash(void *argument) {
    const Way *way = static_cast<const Way *>(argument);
    const char *name = way->name;
    tell(name);
    Serial.flush();
    handlerHangs = strcmp(name, "hang") == 0;
    kept.way = static_cast<uint32_t>(way - ways);
    kept.hz = stepper != nullptr && stepper->isRunning() ? orderedHz : 0;
    kept.handled = 0;
    kept.order = look();
    kept.magic = keptMagic;
    if (strcmp(name, "abort") == 0) abort();
    if (strcmp(name, "restart") == 0) esp_restart();
    if (strcmp(name, "stuck") == 0) {
        portDISABLE_INTERRUPTS();
        for (;;) {}
    }
    *reinterpret_cast<volatile uint32_t *>(4) = 1;
    for (;;) {}
}


// ----- a crash in the middle of a stroke -----

constexpr float slowestMmS = 3, fastestMmS = 20;
constexpr uint32_t armedForMs = 20000;
struct Aim {
    long from, to;
};
Aim aim;
std::atomic<bool> armed{false}, press{false};

// Looks every millisecond, and crashes the firmware as soon as the rod is on its way between the two places at 20 mm/s or less.
void waitForAim(void *) {
    const uint32_t since = millis();
    while (millis() - since < armedForMs) {
        const float at = outMm(), speed = mmPerSecond();
        if (stepper->isRunning() && at >= aim.from && at <= aim.to && speed >= slowestMmS && speed <= fastestMmS) {
            orderedHz = static_cast<uint32_t>(speed * (1_mm));
            crash(const_cast<Way *>(&ways[1]));
        }
        vTaskDelay(1);
    }
    armed = false;
    refuse("arm_nothing");
    vTaskDelete(nullptr);
}

void arm(const char *rest) {
    char *end = nullptr;
    const long from = strtol(rest, &end, 10);
    if (end == rest) return refuse("usage");
    const char *second = end;
    const long to = strtol(second, &end, 10);
    if (end == second || *end != '\0') return refuse("usage");
    if (stepper == nullptr || !calibration.isHomed || !stateMachine->is("strokeEngine.idle"_s)) return refuse("not_ready");
    if (from < 30 || to <= from || to > strokeMm() - 30) return refuse("range");
    if (!getOssmHatStatus().discoveryComplete || !getOssmHatStatus().passive) return refuse("hat");
    if (armed.exchange(true)) return refuse("armed_already");
    quiet();
    aim = {from, to};
    if (xTaskCreatePinnedToCore(waitForAim, "crash", 4096, nullptr, 5, nullptr, 1) != pdPASS) {
        armed = false;
        return refuse("task");
    }
    tell("arm");
}

}  // namespace

bool takePress() { return press.exchange(false); }

void beforeStepper() {
    if (kept.magic != keptMagic) return;
    restarted = true;
    before = look();
#ifdef CRASH_COUNT_PIN
    // Proof that the counter still counts: only where the timer has lost the pin, and never on the motor's.
    if (before.signal == SIG_GPIO_OUT_IDX) byHand = threeByHand();
#endif
}

void afterStepper() {
#ifdef CRASH_COUNT_PIN
    GPIO.out_w1tc = 1UL << motorsOwnStepPin;
    gpio_matrix_out(motorsOwnStepPin, SIG_GPIO_OUT_IDX, false, false);
    pinMode(motorsOwnStepPin, OUTPUT);
    digitalWrite(motorsOwnStepPin, LOW);
#endif
    startCounter();
    esp_register_shutdown_handler(atShutdown);
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "crash ", 6) != 0) return false;
    const char *rest = command + 6;
    if (strcmp(rest, "where") == 0) return tell("where"), true;
    if (strcmp(rest, "quiet") == 0) return quiet(), true;
    if (strcmp(rest, "press") == 0) return press = true, tell("press"), true;
#ifndef CRASH_COUNT_PIN
    if (strncmp(rest, "arm ", 4) == 0) return arm(rest + 4), true;
#endif
#ifdef CRASH_COUNT_PIN
    if (strncmp(rest, "spin ", 5) == 0) return spin(rest + 5), true;
    if (strncmp(rest, "power ", 6) == 0) return power(rest + 6), true;
#else
    if (strncmp(rest, "go ", 3) == 0) return go(rest + 3), true;
#endif
    if (strcmp(rest, "halt") == 0) {
        if (stepper != nullptr) stepper->stopMove();
        return tell("halt"), true;
    }
    for (const Way &way : ways) {
        if (strcmp(rest, way.name) != 0) continue;
        xTaskCreatePinnedToCore(crash, "crash", 4096, const_cast<Way *>(&way), 10, nullptr, way.core);
        return true;
    }
    refuse("usage");
    return true;
}

void consolePoll() {
    static bool announced = false;
    if (announced) return;
    announced = true;
#ifdef CRASH_COUNT_PIN
    constexpr bool counts = true;
#else
    constexpr bool counts = false;
#endif
    Serial.printf("RAD_CRASH_BENCH {\"step_pin\":%d,\"counts\":%s,\"repair\":%s,"
                  "\"note\":\"this firmware can be crashed over USB: a bench build, never a release\"}\n",
                  stepPin, counts ? "true" : "false", __wrap_xt_unhandled_exception != nullptr ? "true" : "false");
    tellPulses();
}

}  // namespace crash_bench

// Both are called by the crash handler after it has started its watchdog, and
// after the repair has done its work. An abort() prints no registers.
extern "C" {
void __real_panic_print_registers(const void *frame, int core);
void __real_panic_print_backtrace(const void *frame, int core);
void IRAM_ATTR __wrap_panic_print_registers(const void *frame, int core) {
    crash_bench::inHandler();
    while (crash_bench::handlerHangs) {}
    __real_panic_print_registers(frame, core);
}
void IRAM_ATTR __wrap_panic_print_backtrace(const void *frame, int core) {
    crash_bench::inHandler();
    __real_panic_print_backtrace(frame, core);
}
}
