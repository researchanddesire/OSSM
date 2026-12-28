// A Stop has to hold wherever it falls. This runs the installed FastAccelStepper
// and motorMotion.cpp, both unchanged, in simulated time: the library's task
// looks every 4 ms, and the queue lets its pulses out as the ESP32 does
// (StepperISR_idf4_esp32_mcpwm_pcnt.cpp). pr-firmware.yml builds and runs it.
#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>

// The board's numbers in place of the library's own for a computer.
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

// The library locks only its own core. In this test the other core can come in
// wherever such a lock opens, and where a target has just been taken over.
void otherCore(bool justTakenOver = false);
#include "fas_arch/test_pc.h"
#undef fasEnableInterrupts
#define fasEnableInterrupts() otherCore()

#include "FastAccelStepper.h"
#include "fas_queue/base.h"
#define PD_TEST_QUEUE_H
#define SET_DIRECTION_PIN_STATE(q, high) ((void)0)
#define SET_ENABLE_PIN_STATE(q, pin, high) ((void)0)

uint64_t ticksNow = 0;
int32_t carriage = 0;           // where the pulses really brought it

// A pulse leaves at the start of each period. With its last pulse a command is
// done and the next one is loaded; without a next one "running" ends at once,
// and the timer at the end of the period.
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

#define printf(...) ((void)0)
#define puts(...) ((void)0)
#include "FastAccelStepper.cpp"
#include "FastAccelStepperEngine.cpp"
#include "fas_queue/queue_add_entry.cpp"
#include "fas_queue/queue_init.cpp"
#include "fas_queue/queue_utils.cpp"
#include "fas_ramp/RampCalculator.cpp"
#include "fas_ramp/RampControl.cpp"
#define update() update(); otherCore(true)
#include "fas_ramp/RampGenerator.cpp"
#undef update
#include "log2/Log2Representation.cpp"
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

// What motorMotion.cpp needs from the rest of the firmware: the safety service
// with its lock, and a Stop that can come from another task at any moment.
#include "auto_depth_logic.h"
#include "homing_session.h"
#include "motorMotion.h"
#include "pressure_hold_logic.h"
#include "services/driveGuard.h"
#include "services/motorSafety.h"
#include "teach_logic.h"

uint32_t millis() { return static_cast<uint32_t>(ticksNow / (TICKS_PER_S / 1000)); }
void waitMs(double ms);
void vTaskDelay(uint32_t ms) { waitMs(ms); }
void delayMicroseconds(uint32_t us);
uint64_t revision = 1;
bool lockHeld = false, stopWaits = false;
std::function<void()> stopAtOwnerCheck;

#include "services/motorMotion.cpp"

CalibrationState calibration;
void logHomeDropped(const char *) {}
namespace driveGuard {  // sets no limits here
uint32_t speedCeilingHz() { return 0; }
float accelShare() { return 1; }
bool braking() { return false; }
uint32_t limitsGeneration() { return 0; }
void noteSlowed() {}
}  // namespace driveGuard
bool motorSafetyCanEnableOutputs() { return true; }
bool motorSafetyEventCurrent(uint64_t asked) {
    const bool current = asked == revision;
    // The Stop comes right after the answer. While the lock is held it waits.
    if (stopAtOwnerCheck) {
        if (lockHeld) stopWaits = true;
        else std::exchange(stopAtOwnerCheck, nullptr)();
    }
    return current;
}
bool runMotorPatternCommand(uint64_t owner, MotorHomingAction action, void *context) {
    lockHeld = true;
    const bool done = motorSafetyEventCurrent(owner) && action(context) && motorSafetyEventCurrent(owner);
    lockHeld = false;
    if (std::exchange(stopWaits, false)) std::exchange(stopAtOwnerCheck, nullptr)();
    return done;
}

FastAccelStepperEngine engine;
FastAccelStepper *pulse = nullptr;
MotionAxis *motor = nullptr;
double nextLookMs = 0;
char situation[160] = "";

void require(bool held, const char *what) {
    if (held) return;
    std::fprintf(stderr, "FAILED: %s\n        %s\n", what, situation);
    std::_Exit(1);
}
double nowMs() { return ticksNow * 1000.0 / TICKS_PER_S; }
void advanceTo(double ms) {
    ticksNow = std::max(ticksNow, static_cast<uint64_t>(std::llround(ms * (TICKS_PER_S / 1000))));
    fas_queue[0].advance();
}

// The task that stops, on the other core. It runs only when its time has come,
// and the rest waits until it sleeps or ends.
class StopTask {
public:
    void start(std::function<void()> body) {
        running_ = true;
        wakeMs_ = nowMs();
        thread_ = std::thread([this, body] {
            switchTo(true, true);
            body();
            running_ = false;
            switchTo(false, false);
        });
    }
    void sleep(double ms) { wakeMs_ = nowMs() + ms; switchTo(false, true); }
    void poll() {
        if (!running_ || nowMs() < wakeMs_) return;
        switchTo(true, false);
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this] { return !mine_; });
        lock.unlock();
        if (!running_) thread_.join();
    }
    bool running() const { return running_; }
private:
    // Hands over and, on this task's own side, waits for the next turn.
    void switchTo(bool mine, bool waitForTurn) {
        std::unique_lock<std::mutex> lock(mutex_);
        if (!(mine && waitForTurn)) { mine_ = mine; changed_.notify_all(); }
        if (waitForTurn) changed_.wait(lock, [this] { return mine_; });
    }
    std::thread thread_;
    std::mutex mutex_;
    std::condition_variable changed_;
    bool mine_ = false, running_ = false;
    double wakeMs_ = 0;
} stopTask;

void delayMicroseconds(uint32_t us) { stopTask.sleep(us / 1000.0); }

// Inside the library's look: 2 us from lock to lock, while pulses go out and the
// other core works. The Stop comes at one chosen lock.
bool inLook = false;
int placesLeft = 0;
double lookBeganMs = 0, longestLookMs = 0, heldUpMs = 0, nextStopMs = 0;
std::function<void()> stopInLook;
void otherCore(bool justTakenOver) {
    if (!inLook) return;
    inLook = false;             // what follows is not part of the look
    advanceTo(nowMs() + 0.002);
    if (stopInLook && --placesLeft == 0) {
        // Held up right here, a look drops both stops, because the library
        // clears their flag for the new target. Then the next one ends it.
        if (justTakenOver && heldUpMs > 0) longestLookMs += nextStopMs;
        stopTask.start(std::exchange(stopInLook, nullptr));
        for (double held = 0; held < heldUpMs; held += 0.02) {
            stopTask.poll();
            advanceTo(nowMs() + 0.02);
        }
    }
    stopTask.poll();
    require(nowMs() - lookBeganMs < longestLookMs, "the library's task does not come back from its look");
    inLook = true;
}
void waitMs(double ms) {
    const double until = nowMs() + ms;
    while (nowMs() < until || nextLookMs <= until) {
        // The other task and the pulses move on in steps of at most 0.05 ms.
        const double next = std::min({nowMs() + 0.05, until, std::max(nextLookMs, nowMs())});
        advanceTo(next);
        stopTask.poll();
        if (nextLookMs <= nowMs() + 1e-6) {
            lookBeganMs = nowMs();
            inLook = true;
            engine.manageSteppers();
            inLook = false;
            nextLookMs = lookBeganMs + DELAY_MS_BASE;
        }
        if (nowMs() >= until - 1e-6) break;
    }
}
void begin(int planningMs) {
    ++revision;
    carriage = 0;
    engine = {};
    engine.init();
    pulse = engine.stepperConnectToPin(14);
    pulse->setDirectionPin(27, false);
    pulse->setForwardPlanningTimeInMs(planningMs);
    motor = initializeMotorMotion(pulse);
    nextLookMs = nowMs() + 1;
    longestLookMs = 1;
}
constexpr int32_t mm = 20;
void speed(int percent) {       // as Simple Penetration sets it
    motor->setAcceleration(200 * percent * percent);
    motor->setSpeedInHz(200 * percent);
}
void speed(float mmS, float mmS2) {  // as the modes for an OSSM HAT set them
    motor->setSpeedInHz(static_cast<uint32_t>(mmS * mm));
    motor->setAcceleration(static_cast<int32_t>(mmS2 * mm));
}
int8_t order(int32_t target) { return motor->moveToForOwner(target, revision, motorSafetyEventCurrent); }
int8_t patternEntry(int32_t target) {  // the first step of a drawn pattern
    using drawn_pattern::Frame;
    return submitPatternFrame(target, revision, 0, 0, false).state == Frame::Retry ? 0 : -1;
}
int32_t queueEnd() { return pulse->getPositionAfterCommandsCompleted(); }

// The two stops of motorSafety.cpp. Both revoke first.
bool stopHeld = false;
void stop() {
    ++revision;
    stopHeld = drawn_pattern::stopUntilIdle([] { motor->forceStop(); }, motorPulsesPlanned,
                                            [] { stopTask.sleep(1); });
}
// The monitor never waits. It stops again every 5 ms while a fault is latched.
void stopForFault() {
    ++revision;
    for (int looks = 0; looks < 4; ++looks) {
        motor->forceStop();
        stopTask.sleep(5);
    }
    stopHeld = true;
}

void reach(int32_t target, const char *otherwise) {
    require(order(target) == 0, otherwise);
    for (int ms = 0; motor->isRunning() && ms < 3000; ++ms) waitMs(1);
    require(carriage == target && motor->getCurrentPosition() == target, otherwise);
}

// Nothing but the pulses that were already queued may follow a stop, and the
// count stays exact. Playing again mostly orders the same target as before.
unsigned furthest = 0;
void checkStopped(int32_t planned, int32_t allowance, int32_t before) {
    waitMs(200);
    const int32_t end = carriage;
    const int32_t beyond = std::abs(end - planned);
    furthest = std::max<unsigned>(furthest, beyond);
    require(beyond <= allowance, "the carriage went on after a stop");
    require(!stopTask.running() && stopHeld, "the stop did not report that it held");
    require(!motor->isRunning() && !motorPulsesPlanned(), "pulses are still planned after a stop");
    require(motor->getCurrentPosition() == end, "the count is off after a stop");
    ++revision;
    speed(50);
    reach(before, "the target from before the stop is not reached afterwards");
    reach(end + 20 * mm, "the next target is not reached");
}

struct Case {
    const char *name;
    void (*lead)();             // up to the moment of the last target
    int32_t target;
    int8_t (*give)(int32_t) = order;
};
const Case cases[] = {
    {"from rest", [] { speed(20); waitMs(6); }, -80 * mm},
    {"from rest, after another stop", [] { speed(20); stopTask.start(stop); waitMs(12); }, -80 * mm},
    {"at the first step of a drawn pattern", [] { speed(20); stopTask.start(stop); waitMs(12); }, -1, patternEntry},
    {"at the slow end of a stroke", [] {
         speed(5);
         require(order(-4 * mm) == 0, "order");
         while (motor->getCurrentPosition() != -4 * mm) waitMs(0.05);
         require(motor->isRunning(), "the pause after the last step still runs");
     }, 0},
    {"right after a stroke, the next one", [] {
         speed(5);
         require(order(-4 * mm) == 0, "order");
         while (motor->isRunning()) waitMs(0.05);
         require(motor->getCurrentPosition() == -4 * mm, "the stroke is over");
     }, 0},
    {"while moving, further on", [] {
         speed(20);
         require(order(-80 * mm) == 0, "order");
         waitMs(150);
     }, -120 * mm},
    {"while moving, back again", [] {
         speed(20);
         require(order(-80 * mm) == 0, "order");
         waitMs(150);
     }, 0},
    {"homing's way back from the end stop", [] {
         motor->setAcceleration(200000);
         motor->setSpeedInHz(500);
         require(order(100 * mm) == 0, "order");
         waitMs(100);
         motor->stopMove();
         motor->setSpeedInHz(5000);
     }, 0},
    {"Pressure Hold, a contact: on to the press", [] {
         const pressure_hold::Config hold;
         speed(hold.approachMmS, hold.approachMmS2);
         require(order(-160 * mm) == 0, "order");
         waitMs(200);
         motor->stopMove();
         speed(hold.pressMmS, hold.pressMmS2);
     }, -50 * mm},
    {"Pressure Hold, a release: back from the press", [] {
         const pressure_hold::Config hold;
         speed(hold.pressMmS, hold.pressMmS2);
         require(order(-50 * mm) == 0, "order");
         waitMs(200);
         motor->stopMove();
         speed(hold.retractMmS, hold.retractMmS2);
     }, 0},
    {"Find Depth, a contact: back from it", [] {
         const auto_depth::Config find;
         speed(find.approachMmS, find.approachMmS2);
         require(order(-160 * mm) == 0, "order");
         waitMs(200);
         motor->stopMove();
         while (motor->isRunning()) waitMs(0.25);
         speed(find.retractMmS, find.retractMmS2);
     }, 20 * mm},
    {"Teach by Hand, following a hand at 100 mm/s", [] {
         const teach::Config follow;
         speed(follow.followMmS, follow.followMmS2);
         for (int reading = 1; reading <= 20; ++reading) {  // 11 ms apart
             require(order(-22 * reading) == 0, "order");
             waitMs(11);
         }
     }, -22 * 21},
    // belt_tension.cpp: pushMmS, accelMmS2
    {"belt test, the carriage gives way: back from the stop", [] {
         speed(10, 200);
         require(order(20 * mm) == 0, "order");
         waitMs(200);
         motor->stopMove();
     }, 0},
};

int main() {
    for (const int planningMs : {8, 20}) for (const Case &test : cases) {
        // At any moment between two looks: the library's next look comes 0 to
        // 4 ms after the target, and the stop 0 to 6 ms after it.
        furthest = 0;
        for (double lookIn = 0.1; lookIn < 4; lookIn += 0.3) for (double after = 0; after < 6; after += 0.35) {
            std::snprintf(situation, sizeof(situation), "%s, planning %d ms ahead: look %.2f ms after the target, stop %.2f ms after it",
                          test.name, planningMs, lookIn, after);
            begin(planningMs);
            test.lead();
            nextLookMs = nowMs() + lookIn;
            require(test.give(test.target) == 0, "order");
            waitMs(after);
            const int32_t planned = queueEnd();
            stopTask.start(stop);
            stopTask.poll();
            checkStopped(planned, 0, test.target);
        }
        // In the middle of a look, at each place where the other core can come
        // in. The look goes on at once, or another task holds it up right there.
        // What the looks until the next stop could queue is allowed.
        int places = 0;
        for (const bool fault : {false, true}) for (const double held : {0.0, 0.3}) for (places = 0;; ++places) {
            std::snprintf(situation, sizeof(situation), "%s, planning %d ms ahead: %s inside a look held up %.1f ms, place %d",
                          test.name, planningMs, fault ? "fault" : "stop", held, places);
            begin(planningMs);
            heldUpMs = held;
            nextStopMs = fault ? 5 : 1;
            test.lead();
            require(test.give(test.target) == 0, "order");
            placesLeft = places + 1;
            int32_t planned = 0;
            stopInLook = [&] { planned = queueEnd(); fault ? stopForFault() : stop(); };
            waitMs(nextLookMs - nowMs());
            if (std::exchange(stopInLook, nullptr)) break;
            checkStopped(planned, 5 * (planningMs + (fault ? 10 : 5)), test.target);
        }
        require(places > 5, "too few places inside a look were tried");
        // Between the look at the owner and the target.
        std::snprintf(situation, sizeof(situation), "%s, planning %d ms ahead: stop between owner check and target",
                      test.name, planningMs);
        begin(planningMs);
        test.lead();
        int32_t planned = 0;
        stopAtOwnerCheck = [&] {
            planned = queueEnd();
            stopTask.start(stop);
            stopTask.poll();
        };
        test.give(test.target);
        require(!stopAtOwnerCheck, "the stop came");
        checkStopped(planned, 0, test.target);
        std::fprintf(stderr, "Stops hold %s, planning %d ms ahead; %d places inside a look, at most %.2f mm more\n",
                     test.name, planningMs, places, furthest / double(mm));
    }
}
