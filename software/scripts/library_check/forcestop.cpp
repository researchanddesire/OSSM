// Does forceStop() hold when a new target was given just before it? The library itself, unchanged, in simulated time:
// fill_queue() every 4 ms, and a queue that lets its pulses out like the ESP32's.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>

#define PD_TEST_CONFIG_H
#define MAX_STEPPER 1
#define NUM_QUEUES 1
#define QUEUE_LEN 32
#define TICKS_PER_S 16000000L
#define MIN_CMD_TICKS (TICKS_PER_S / 5000)
#define MIN_DIR_DELAY_US 200
#define MAX_DIR_DELAY_US 4095
#define DELAY_MS_BASE 4
#define SUPPORT_UNSAFE_ABS_SPEED_LIMIT_SETTING
#define SUPPORT_QUEUE_ENTRY_START_POS_U16
#define noop_or_wait

std::function<void()> otherCore;        // comes in once, where the ramp generator has just taken over a new target
#include "fas_arch/test_pc.h"
#define printf(...) ((void)0)
#define puts(...) ((void)0)
#include "FastAccelStepper.h"
#include "fas_queue/base.h"
#define PD_TEST_QUEUE_H
#define SET_DIRECTION_PIN_STATE(q, high) ((void)0)
#define SET_ENABLE_PIN_STATE(q, pin, high) ((void)0)

uint64_t ticksNow = 0;
int32_t carriage = 0;

class StepperQueue : public StepperQueueBase {
public:
#include "fas_queue/protocol.h"
    bool running = false, timer = false, loaded = false;
    uint16_t performed = 0;
    uint64_t periodEnds = 0;
    void _pd_initVars() { max_speed_in_ticks = 80; }
    bool isRunning() const { return running; }
    bool isReadyForCommands() const { return running || !timer; }
    void setDirPin(uint8_t pin, bool high) { dirPin = pin; dirHighCountsUp = high; }
    const queue_entry &current() const { return entry[read_idx & QUEUE_LEN_MASK]; }
    void next() {
        performed = 0;
        ++read_idx;
        loaded = running = read_idx != next_write_idx;
    }
    void period(uint64_t at) {
        periodEnds = at + current().ticks;
        if (current().steps == 0) return next();
        carriage += current().countUp ? 1 : -1;
        if (++performed == current().steps) next();
    }
    void advance() {
        while (timer && periodEnds <= ticksNow) {
            if (loaded) period(periodEnds);
            else timer = false;
        }
    }
};
#if __has_include("pd_test/dir_change_pause.h")
#include "pd_test/dir_change_pause.h"
#endif

// Under TEST the library ends the program where it gives up a ramp. On a board it goes on, so it does here, counted.
int givenUp = 0;
#undef assert
#define assert(x) ((void)((x) || ++givenUp))
#include "FastAccelStepper.cpp"
#include "FastAccelStepperEngine.cpp"
#include "fas_queue/queue_add_entry.cpp"
#include "fas_queue/queue_init.cpp"
#include "fas_queue/queue_utils.cpp"
#include "fas_ramp/RampCalculator.cpp"
#include "fas_ramp/RampControl.cpp"
#define update() update(); if (otherCore) { auto now = otherCore; otherCore = nullptr; now(); }
#include "fas_ramp/RampGenerator.cpp"
#undef update
#include "log2/Log2Representation.cpp"
#include <cassert>
#undef printf
#undef puts
#undef abs
#undef min
#undef max
#undef inline

void inject_fill_interrupt(int) {}
void fas_init_engine(FastAccelStepperEngine *) {}
StepperQueue *StepperQueue::tryAllocateQueue(FastAccelStepperEngine *, uint8_t) {
    fas_queue[0] = {};
    fas_queue[0]._initVars();
    return &fas_queue[0];
}
#ifdef HAS_SYNC_START        // the newest state splits the start of several motors, which this check never uses
AqeResultCode FastAccelStepperEngine::_syncStart(FastAccelStepper **, uint8_t) { return AqeResultCode::OK; }
#endif
void StepperQueue::init(uint8_t, uint8_t) {}
void StepperQueue::connect() {}
void StepperQueue::disconnect() {}
void StepperQueue::startQueue() {
    performed = 0;
    running = timer = loaded = true;
    period(ticksNow);
}
void StepperQueue::forceStop() {
    running = loaded = false;
    read_idx = next_write_idx;
}
int32_t StepperQueue::getCurrentPosition() const {
    if (read_idx == next_write_idx) return queue_end.pos;
    const auto start = static_cast<int16_t>(current().start_pos_last16 - static_cast<uint16_t>(queue_end.pos));
    return queue_end.pos + start + (current().countUp ? performed : -performed);
}

struct Rig {
    FastAccelStepperEngine engine;
    FastAccelStepper *motor;
    uint64_t look;
    Rig(uint32_t speed, int planMs) {
        ticksNow = 0;
        carriage = 0;
        engine.init();
        motor = engine.stepperConnectToPin(14);
        motor->setDirectionPin(27);
        motor->setForwardPlanningTimeInMs(planMs);
        motor->setSpeedInHz(speed);
        motor->setAcceleration(speed * 20);
        look = 0;
    }
    void run(double ms) {
        const uint64_t until = ticksNow + static_cast<uint64_t>(ms * TICKS_PER_S / 1000);
        while (ticksNow < until) {
            ticksNow += TICKS_PER_S / 100000;       // 10 us
            fas_queue[0].advance();
            if (ticksNow >= look) {
                look += TICKS_PER_S / 250;          // every 4 ms
                engine.manageSteppers();
            }
        }
    }
};

struct Result { int stops = 0, lost = 0, farthest = 0; };

// What is in the queue when the stop comes may still run: the planning time at full speed, and two commands.
void judge(Result &all, uint32_t speed, int planMs, int32_t before, int32_t target) {
    const int went = std::abs(carriage - before);
    ++all.stops;
    if (went > static_cast<int>(speed * (planMs + 5) / 1000) + 2) {
        ++all.lost;
        all.farthest = std::max(all.farthest, went);
        assert(carriage == target);
    }
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    enum { Alone, AfterTarget, OtherCore, MoveZeroFirst };
    const char *names[] = {"stop alone", "stop after a new target", "stop from the other core during the takeover", "move(0), then stop"};
    for (int how : {Alone, AfterTarget, OtherCore, MoveZeroFirst}) {
        Result all;
        givenUp = 0;
        for (int planMs : {8, 20}) {
            for (uint32_t speed : {1000u, 5000u, 20000u}) {
                for (int place = 0; place < 40; ++place) {                          // of the 4 ms between two looks
                    for (int wait = 0; wait < (how == AfterTarget || how == MoveZeroFirst ? 40 : 1); ++wait) {   // target to stop, in 0.1 ms
                        Rig rig(speed, planMs);
                        rig.motor->moveTo(100000);
                        rig.run(400 + place * 0.1);
                        int32_t before = carriage;
                        int32_t target = 100000;
                        if (how == Alone) {
                            rig.motor->forceStop();
                        } else {
                            target = before - 20000;
                            if (how == OtherCore) otherCore = [&] { before = carriage; rig.motor->forceStop(); };
                            rig.motor->moveTo(target);
                            if (how != OtherCore) {
                                rig.run(wait * 0.1);
                                before = carriage;
                                if (how == MoveZeroFirst) rig.motor->move(0);
                                rig.motor->forceStop();
                            }
                        }
                        rig.run(25000);
                        assert(!otherCore);
                        judge(all, speed, planMs, before, target);
                    }
                }
            }
        }
        std::printf("%-46s %5d stops, %5d lost, farthest %6d steps, ramp given up by the library %d times\n", names[how], all.stops, all.lost,
                    all.farthest, givenUp);
    }
}
