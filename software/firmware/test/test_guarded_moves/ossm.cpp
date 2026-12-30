// The simulated OSSM of ossm.h.

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ----------------------------------------------------- the pulse library
// It brings what it needs to run on a computer (TEST), without a clock. Here
// it gets one, and a queue that lets its pulses out as the ESP32 does.

#define TEST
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
#include "fas_arch/test_pc.h"
#define printf(...) ((void)0)
#define puts(...) ((void)0)
#include "FastAccelStepper.h"
#include "fas_queue/base.h"
#define PD_TEST_QUEUE_H
#define SET_DIRECTION_PIN_STATE(q, high) ((void)0)
#define SET_ENABLE_PIN_STATE(q, pin, high) ((void)0)

namespace {
uint64_t ticksNow = 0;
int32_t carriageSteps = 0;
}  // namespace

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
        carriageSteps += current().countUp ? 1 : -1;
        if (++performed == current().steps) next();
    }
    void advance() {
        while (timer && periodEnds <= ticksNow) {
            if (loaded) period(periodEnds);
            else timer = false;
        }
    }
};
// Under TEST the library ends the program where it gives a ramp up. On a board
// it goes on.
#undef assert
#define assert(x) ((void)(x))
#include "FastAccelStepper.cpp"
#include "FastAccelStepperEngine.cpp"
#include "fas_queue/queue_add_entry.cpp"
#include "fas_queue/queue_init.cpp"
#include "fas_queue/queue_utils.cpp"
#include "fas_ramp/RampCalculator.cpp"
#include "fas_ramp/RampControl.cpp"
#include "fas_ramp/RampGenerator.cpp"
#include "log2/Log2Representation.cpp"
#undef printf
#undef puts
#undef abs
#undef min
#undef max
#undef inline
#undef test
#undef micros
#undef digitalWrite
#undef pinMode
#undef LOW
#undef HIGH
#undef ISR
#undef _BV
#undef PROGMEM
#undef pgm_read_byte_near
#undef TEST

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

// --------------------------------------------------- stand-ins for the board

#include <Arduino.h>

#include "ossm.h"
#undef abs
#undef min
#undef max
#undef round

namespace {
uint32_t nowMs() { return static_cast<uint32_t>(ticksNow / (TICKS_PER_S / 1000)); }

// Stroke Engine's own task. It has the turn until it sleeps.
class Task {
public:
    struct Ends {};
    void start(void (*body)(void *), void *context) {
        wakeAt_ = nowMs() + 1;
        thread_ = std::thread([=] {
            mine() = this;
            try {
                waitForTurn();
                body(context);
            } catch (Ends &) {
            }
            std::lock_guard<std::mutex> lock(mutex_);
            ended_ = true;
            turn_ = false;
            changed_.notify_all();
        });
    }
    bool started() const { return thread_.joinable(); }
    void runIfDue() {
        if (!started() || ended_ || static_cast<int32_t>(nowMs() - wakeAt_) < 0) return;
        if (waits_ && !notified_) return;
        // A notice from before the wait is kept for it, as FreeRTOS does.
        if (waits_) waits_ = notified_ = false;
        giveTurn();
    }
    void end() {
        if (!started()) return;
        over_ = true;
        if (!ended_) giveTurn();
        thread_.join();
    }
    void sleep(uint32_t ms) {
        wakeAt_ = nowMs() + ms;
        handBack();
    }
    void waitForNotice() {
        waits_ = true;
        handBack();
    }
    void notify() { notified_ = true; }
    // Somebody else comes first now. The task is due again at once.
    void interrupt() {
        interrupted_ = true;
        handBack();
    }
    bool interrupted() const { return interrupted_; }
    void goOn() {
        if (interrupted_) giveTurn();
    }
    static Task *&mine() {
        thread_local Task *task = nullptr;
        return task;
    }

private:
    void giveTurn() {
        std::unique_lock<std::mutex> lock(mutex_);
        interrupted_ = false;
        turn_ = true;
        changed_.notify_all();
        changed_.wait(lock, [this] { return !turn_; });
    }
    void handBack() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            turn_ = false;
            changed_.notify_all();
        }
        waitForTurn();
    }
    void waitForTurn() {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait(lock, [this] { return turn_; });
        if (over_) throw Ends{};
    }
    std::thread thread_;
    std::mutex mutex_;
    std::condition_variable changed_;
    bool turn_ = false, ended_ = false, over_ = false;
    bool waits_ = false, notified_ = false, interrupted_ = false;
    uint32_t wakeAt_ = 0;
};
std::unique_ptr<Task> strokingTask;

// Stroke Engine's task and the play loop run at the same time. Before each of
// their calls to the axis, and at each lock, the other one can come first: at
// this one of these points from now on (0: at none).
int strokesPoint = 0, stopsPoint = 0;
bool strokesCameFirst = false;
// The points of the turns, from one sleep to the next, in which the strokes
// change the move that runs.
struct {
    bool on = false, changes = false;
    int point = 0;
    std::vector<int> turn, found;
    void next(bool change) {
        turn.push_back(++point);
        changes = changes || change;
    }
    void turnEnds() {
        if (changes) found.insert(found.end(), turn.begin(), turn.end());
        turn.clear();
        changes = false;
    }
} record;
void switchPoint(bool changesTheMove = false) {
    if (Task::mine() != nullptr) {
        if (record.on) record.next(changesTheMove);
        if (strokesPoint > 0 && --strokesPoint == 0) Task::mine()->interrupt();
    } else if (stopsPoint > 0 && --stopsPoint == 0) {
        strokesCameFirst = strokingTask->interrupted();
        strokingTask->goOn();
    }
}

// ArduinoFake wants a mock for each of these.
uint32_t simulatedMillis() { return nowMs(); }
void simulatedDelayUs(uint32_t) {}
long arduinoMap(long x, long inMin, long inMax, long outMin, long outMax) {
    return (x - inMin) * (outMax - outMin) / (inMax - inMin) + outMin;
}
struct SilentSerial {
    template <class Value> void println(const Value &) {}
    template <class... Values> void printf(const char *, const Values &...) {}
} silentSerial;
}  // namespace
#define millis simulatedMillis
#define delayMicroseconds simulatedDelayUs
#define Serial silentSerial

// FreeRTOS, as far as motorMotion.cpp and StrokeEngine.cpp use it.
using TickType_t = uint32_t;
using BaseType_t = int;
using TaskHandle_t = void *;
using SemaphoreHandle_t = void *;
struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
#define portENTER_CRITICAL(mux) (switchPoint(), (void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux), switchPoint())
#define pdTRUE 1
#define pdPASS 1
#define portMAX_DELAY 0xffffffffu
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(ms) (static_cast<TickType_t>(ms))
#define ESP_LOGE(...) ((void)0)
inline TickType_t xTaskGetTickCount() { return nowMs(); }
inline void vTaskDelay(TickType_t ticks) {
    if (Task::mine() != nullptr) record.turnEnds(), Task::mine()->sleep(ticks);
    else ossm::runMs(ticks);
}
inline void vTaskSuspend(TaskHandle_t) {}
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) { Task::mine()->waitForNotice(); return 1; }
inline void xTaskNotifyGive(TaskHandle_t task) { static_cast<Task *>(task)->notify(); }
inline BaseType_t xTaskCreatePinnedToCore(void (*body)(void *), const char *, uint32_t, void *context, unsigned,
                                          TaskHandle_t *handle, BaseType_t) {
    strokingTask = std::make_unique<Task>();
    *handle = strokingTask.get();
    strokingTask->start(body, context);
    return pdPASS;
}
// Stroke Engine's task keeps its lock while it brakes for the Force Limit. The
// play loop waits for it then, and the time goes on.
bool playLoopWaits = false;
inline SemaphoreHandle_t xSemaphoreCreateMutex() { return new bool(false); }
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t semaphore, TickType_t) {
    switchPoint();
    bool &taken = *static_cast<bool *>(semaphore);
    if (taken && Task::mine() != nullptr) return 0;
    playLoopWaits = taken;
    while (taken) ossm::runMs(1);
    playLoopWaits = false;
    return taken = true, pdTRUE;
}
inline void xSemaphoreGive(SemaphoreHandle_t semaphore) {
    *static_cast<bool *>(semaphore) = false;
    switchPoint();
}

// ---------------------------------------------------------- the real firmware

#include "../../src/services/motorMotion.cpp"
#define map arduinoMap
#include "../../lib/StrokeEngine/src/StrokeEngine.cpp"
#undef map
// A release image has no lead limit (hat_features.h). Of the session, the
// limit only asks whether Warm Up Mode plays.
#define FIRMWARE_TRACK "staging"
#define OSSM_STATE_SESSION_H
struct {
    bool warmUp = false;
    int strokeCount = 0;  // for test_simple_penetration
    double distanceMeters = 0;
} session;
#include "../../src/services/leadLimit.cpp"

// ----------------------------------------- what the three ask of the firmware

CalibrationState calibration;
void logHomeDropped(const char *) {}

namespace {
uint64_t owner = 1;
float share = 1.0f;
uint32_t ceilingHz = 0, generation = 0;
int slowed = 0;
}  // namespace

namespace driveGuard {
uint32_t speedCeilingHz() { return ceilingHz; }
float accelShare() { return share; }
uint32_t limitsGeneration() { return generation; }
bool braking() { return false; }
void noteSlowed() { ++slowed; }
}  // namespace driveGuard

bool motorSafetyEventCurrent(uint64_t revision) { return revision == owner; }
bool motorSafetyCanEnableOutputs() { return true; }
bool runMotorPatternCommand(uint64_t, MotorHomingAction action, void *context) { return action(context); }

// ------------------------------------------------------------------ the OSSM

namespace ossm {
namespace {
FastAccelStepperEngine pulseEngineUnderTest;
MotionAxis *motor = nullptr;
uint64_t nextFill = 0;
uint64_t sessionEnds = 0;  // 0: it goes on
// The carriage behind its pulses, and its last reading.
double freeMmS = 0, heldAtMm = 0;
uint32_t heldAtMs = 0;
struct {
    uint32_t sequence, atMs;
    float mm, lagMm;
} reading;
std::unique_ptr<StrokeEngine> engine;
uint64_t strokesOwner = 0;
bool looks = false;
std::function<void()> everyMs;  // what a person does meanwhile

// The axis as Stroke Engine has it, with a point before whatever changes a move.
class SteppedAxis final : public MotionAxis {
public:
    void setDirectionPin(uint8_t pin, bool high) override { motor->setDirectionPin(pin, high); }
    bool directionPinHighCountsUp() override { return motor->directionPinHighCountsUp(); }
    void setEnablePin(uint8_t pin, bool low) override { motor->setEnablePin(pin, low); }
    void setAutoEnable(bool enabled) override { motor->setAutoEnable(enabled); }
    bool enableOutputs() override { return motor->enableOutputs(); }
    bool disableOutputs() override { return motor->disableOutputs(); }
    int8_t setSpeedInHz(uint32_t speed) override { return switchPoint(true), motor->setSpeedInHz(speed); }
    int8_t setAcceleration(int32_t value) override { return switchPoint(true), motor->setAcceleration(value); }
    int8_t setBrakeAcceleration(int32_t value) override { return switchPoint(true), motor->setBrakeAcceleration(value); }
    uint32_t getAcceleration() override { return motor->getAcceleration(); }
    uint32_t getSpeedInMilliHz() override { return motor->getSpeedInMilliHz(); }
    uint32_t runningAcceleration() override { return motor->runningAcceleration(); }
    uint32_t runningSpeedInMilliHz() override { return motor->runningSpeedInMilliHz(); }
    Brake runningBrake() override { return motor->runningBrake(); }
    void applySpeedAcceleration() override { switchPoint(true), motor->applySpeedAcceleration(); }
    int8_t moveTo(int32_t position, bool blocking) override { return switchPoint(true), motor->moveTo(position, blocking); }
    int8_t moveToForOwner(int32_t position, uint64_t revision, bool (*validator)(uint64_t), bool blocking) override {
        return switchPoint(true), motor->moveToForOwner(position, revision, validator, blocking);
    }
    int8_t move(int32_t delta, bool blocking) override { return switchPoint(true), motor->move(delta, blocking); }
    bool isRunning() override { return switchPoint(), motor->isRunning(); }
    int32_t getCurrentPosition() override { return motor->getCurrentPosition(); }
    void setCurrentPosition(int32_t position) override { motor->setCurrentPosition(position); }
    void stopMove() override { switchPoint(true), motor->stopMove(); }
    void stopMoveForOwner(uint64_t revision, bool (*validator)(uint64_t)) override {
        switchPoint(true), motor->stopMoveForOwner(revision, validator);
    }
    void forceStop() override { switchPoint(true), motor->forceStop(); }
    void forceStopAndNewPosition(int32_t position) override { switchPoint(true), motor->forceStopAndNewPosition(position); }
} steppedAxis;

void endStrokes() {
    everyMs = nullptr;
    playLoopWaits = false;
    strokesPoint = stopsPoint = 0;
    record = {};
    if (strokingTask != nullptr) strokingTask->end();
    strokingTask.reset();
    engine.reset();
}
}  // namespace

MotionAxis &begin() {
    endStrokes();  // of a test that failed on the way
    ticksNow = nextFill = sessionEnds = 0;
    carriageSteps = 0;
    heldAtMm = heldAtMs = 0;
    reading = {};
    warmUp(false);
    looks = false;
    protect(1);
    pulseEngineUnderTest = {};
    pulseEngineUnderTest.init();
    FastAccelStepper *pulses = pulseEngineUnderTest.stepperConnectToPin(14);
    pulses->setDirectionPin(27);
    pulses->setForwardPlanningTimeInMs(8);  // services/stepper.cpp
    motor = initializeMotorMotion(pulses);
    motor->setSpeedInHz(static_cast<uint32_t>(maxSpeed));
    motor->setAcceleration(static_cast<int32_t>(maxAcceleration));
    return *motor;
}

void runMs(double ms) {
    const uint64_t until = ticksNow + static_cast<uint64_t>(ms * (TICKS_PER_S / 1000));
    while (ticksNow < until) {
        ticksNow += TICKS_PER_S / 100000;  // 10 us
        fas_queue[0].advance();
        if (sessionEnds != 0 && ticksNow >= sessionEnds) {
            sessionEnds = 0;
            ++owner;
            motor->forceStop();
        }
        if (ticksNow >= nextFill) {
            nextFill += TICKS_PER_S / 1000 * DELAY_MS_BASE;
            pulseEngineUnderTest.manageSteppers();
        }
        if (looks && ticksNow % (TICKS_PER_S / 200) == 0) lookAtLead();
        if (ticksNow % (TICKS_PER_S / 1000) != 0) continue;
        if (everyMs) everyMs();
        if (strokingTask != nullptr) strokingTask->runIfDue();
    }
}

double carriageMm() { return carriageSteps / stepsPerMm; }
double brake() { return motor->runningAcceleration() / stepsPerMm; }

void protect(float newShare, double ceilingMmS) {
    share = newShare;
    ceilingHz = static_cast<uint32_t>(ceilingMmS * stepsPerMm);
    ++generation;
}

void endSessionIn(double ms) { sessionEnds = ticksNow + 1 + static_cast<uint64_t>(ms * (TICKS_PER_S / 1000)); }

int slowedMoves() { return slowed; }

void leadLimit(double mmS) { setMotorLeadLimitHz(static_cast<uint32_t>(mmS * stepsPerMm)); }

void warmUp(bool plays, double carriageMmS) {
    session.warmUp = plays;
    freeMmS = carriageMmS;
}

void keepLooking() { looks = true; }

bool lookAtLead() {
    const uint32_t now = nowMs();
    const double most = freeMmS * (now - heldAtMs) / 1000;
    heldAtMm += std::max(-most, std::min(most, carriageMm() - heldAtMm));
    heldAtMs = now;
    if (reading.sequence == 0 || now - reading.atMs >= 20)
        reading = {reading.sequence + 1, now, static_cast<float>(heldAtMm), static_cast<float>(carriageMm() - heldAtMm)};
    if (!::leadLimit::due()) return false;
    ::leadLimit::tick(now, true, reading.sequence, reading.lagMm, reading.mm, reading.atMs, 1, true);
    return true;
}

void streamTo(double mm, double timeMs) {
    const double way = std::fabs(mm * stepsPerMm - motor->getCurrentPosition());
    const double peak = std::min(2 * way / (timeMs / 1000), maxSpeed);
    const auto acceleration = static_cast<uint32_t>(std::min(peak / (timeMs / 2000), maxAcceleration));
    motor->setAcceleration(static_cast<int32_t>(
        motor->isRunning() ? std::max(motor->getAcceleration(), acceleration) : acceleration));
    motor->setSpeedInHz(static_cast<uint32_t>(peak));
    motor->moveToForOwner(static_cast<int32_t>(std::lround(mm * stepsPerMm)), owner, motorSafetyEventCurrent);
}

namespace {
constexpr float railMm = 200, keepoutMm = 6;
machineGeometry geometry{railMm, keepoutMm};
motorProperties motorLimits{};

const char *const patternNames[patterns] = {"Simple Stroke", "Teasing Pounding", "Robo Stroke", "Half'n'Half",
                                           "Deeper",        "Stop'n'Go",        "Insist"};

Pattern *patternAt(int pattern) {
    const char *name = patternNames[pattern];
    switch (pattern) {
        case 1: return new TeasingPounding(name);
        case 2: return new RoboStroke(name);
        case 3: return new HalfnHalf(name);
        case 4: return new Deeper(name);
        case 5: return new StopNGo(name);
        case 6: return new Insist(name);
        default: return new SimpleStroke(name);
    }
}

// The Force Limit's part of the play loop (services/forceLimit.h): the
// carriage stays at the body while the command goes on.
double bodyMm = 1e9;
bool held = false;
bool takeYield() {
    const double lead = carriageMm() - bodyMm;
    const bool meets = !held && lead > 1;
    if (meets || lead <= 0) held = meets;
    return meets;
}
bool yieldWaits() { return true; }
held_stroke::Carriage heldCarriage() {
    const double lead = std::max(0.0, carriageMm() - bodyMm);
    held_stroke::Carriage carriage;
    carriage.known = true;
    carriage.pressing = lead > 0;
    carriage.steps = static_cast<float>((carriageMm() - lead) * stepsPerMm);
    return carriage;
}
}  // namespace

const char *patternName(int pattern) { return patternNames[pattern]; }

Strokes::Strokes(double mm, double speedPercent, int pattern) {
    motorLimits.maxSpeed = static_cast<float>(maxSpeed / stepsPerMm);
    motorLimits.maxAcceleration = static_cast<float>(maxAcceleration / stepsPerMm);
    motorLimits.stepsPerMillimeter = static_cast<float>(stepsPerMm);
    bodyMm = 1e9;
    held = false;
    engine = std::make_unique<StrokeEngine>();
    strokesOwner = owner;
    engine->bindMotionOwner(strokesOwner, motorSafetyEventCurrent);
    engine->begin(&geometry, &motorLimits, &steppedAxis);
    engine->thisIsHome(5.0f, false);
    engine->setStroke(static_cast<float>(mm), false);
    engine->setDepth(static_cast<float>(mm), false);
    engine->setSpeed(static_cast<float>(speedPercent), false);
    engine->setPattern(patternAt(pattern), false);
    engine->startPatternForOwner(strokesOwner);
}

void Strokes::body(double mm) {
    bodyMm = mm;
    engine->setStrokeYield(takeYield, yieldWaits, heldCarriage);
}

void Strokes::depth(double mm) { engine->setDepth(static_cast<float>(mm), false); }
void Strokes::stroke(double mm) { engine->setStroke(static_cast<float>(mm), true); }

Strokes::~Strokes() { endStrokes(); }

void Strokes::remoteSpeed(double speedPercent) { engine->setSpeed(static_cast<float>(speedPercent), true); }

double Strokes::stop() {
    const uint32_t from = nowMs();
    engine->stopMotionForOwner(strokesOwner);
    return nowMs() - from;
}

std::vector<int> Strokes::pointsOfChanges(double ms) {
    record = {};
    record.on = true;
    runMs(ms);
    record.on = false;
    return record.found;
}

void Strokes::haltAt(int point) {
    strokesPoint = point;
    while (!strokingTask->interrupted()) runMs(1);
}

double Strokes::stop(int point, bool &strokesFirst) {
    stopsPoint = point;
    strokesCameFirst = false;
    const double ms = stop();
    stopsPoint = 0;
    strokesFirst = strokesCameFirst;
    return ms;
}

void Strokes::start(double speedPercent) {
    engine->startPatternForOwner(strokesOwner);
    remoteSpeed(speedPercent);
}

}  // namespace ossm
