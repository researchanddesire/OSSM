// The simulated OSSM of rail.h.

#include "board.h"
#include "rail.h"

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "constants/Config.h"
#include "constants/UserConfig.h"
#include "homing_logic.h"
#include "ossm/homing/homing.h"
#include "ossm/state/calibration.h"
#include "ossm/state/error.h"
#include "ossm/state/settings.h"
#include "services/boardSupply.h"
#include "services/driveTuning.h"
#include "services/feedbackTiming.h"
#include "services/forceLimit.h"
#include "services/motor.h"
#include "services/motorFeedback.h"
#include "services/motorMotion.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/ossmHatMode.h"
#include "services/priorityLoan.h"
#include "services/restartRest.h"
#include "services/tasks.h"
#include "soc/gpio_struct.h"

namespace {

constexpr double tickS = 0.001;
constexpr double stepsPerMm = Config::Driver::stepsPerMM;
constexpr double countsPerMm = Config::Hat::countsPerPulse * stepsPerMm;

double now = 0;
bool motorOff = true;  // the enable pin, HIGH; a 57AIM30 doesn't see it

// Plans its moves some milliseconds ahead, as FastAccelStepper does.
// forceStop() lets the planned pulses go out; forceStopAndNewPosition() drops
// them.
class Axis : public MotionAxis {
  public:
    void setDirectionPin(uint8_t, bool) override {}
    bool directionPinHighCountsUp() override { return false; }
    void setEnablePin(uint8_t, bool) override {}
    void setAutoEnable(bool) override {}
    bool enableOutputs() override { motorOff = false; return true; }
    bool disableOutputs() override { motorOff = true; return true; }
    int8_t setSpeedInHz(uint32_t speed) override { nextSpeed_ = speed; return 0; }
    int8_t setAcceleration(int32_t acceleration) override { acceleration_ = acceleration; return 0; }
    uint32_t getAcceleration() override { return static_cast<uint32_t>(acceleration_); }
    uint32_t getSpeedInMilliHz() override { return static_cast<uint32_t>(nextSpeed_ * 1000); }
    void applySpeedAcceleration() override { topSpeed_ = nextSpeed_; }
    int8_t moveTo(int32_t position, bool) override {
        topSpeed_ = nextSpeed_;
        target_ = position;
        moving_ = moving_ || position != planned_;
        return 0;
    }
    int8_t move(int32_t delta, bool blocking) override {
        return moveTo(static_cast<int32_t>(target_) + delta, blocking);
    }
    bool isRunning() override { return planning() || !ahead_.empty(); }
    bool planning() const { return moving_; }
    int32_t getCurrentPosition() override { return count_; }
    void setCurrentPosition(int32_t position) override { forceStopAndNewPosition(position); }
    void stopMove() override { forceStop(); }
    void forceStop() override { moving_ = false; speed_ = 0; }
    void forceStopAndNewPosition(int32_t position) override {
        forceStop();
        ahead_.clear();
        count_ = position;
        planned_ = target_ = position;
    }

    // The steps that go out in this millisecond.
    int32_t tick() {
        while (moving_ && ahead_.size() < 8) plan();
        if (ahead_.empty()) return 0;
        const int32_t steps = ahead_.front() - count_;
        count_ = ahead_.front();
        ahead_.pop_front();
        return steps;
    }

  private:
    void plan() {
        const double left = target_ - planned_;
        const double fastest = std::min(topSpeed_, std::sqrt(2 * acceleration_ * std::fabs(left)));
        const double change = acceleration_ * tickS;
        speed_ += std::clamp(std::copysign(fastest, left) - speed_, -change, change);
        planned_ += speed_ * tickS;
        if (speed_ * left >= 0 && (target_ - planned_) * left <= 0) {
            planned_ = target_;
            forceStop();
        }
        ahead_.push_back(static_cast<int32_t>(std::lround(planned_)));
    }

    double nextSpeed_ = 500, topSpeed_ = 500, acceleration_ = 20000;  // in steps
    double target_ = 0, planned_ = 0, speed_ = 0;
    bool moving_ = false;
    std::deque<int32_t> ahead_;  // one position per millisecond
    int32_t count_ = 0;
} axis;

double speedMmS = 0;  // over the last 10 ms or so
uint32_t atMs = 0, sequence = 0, continuity = 0;  // of the servo's last reading
double servoAmps = 0;
double pressingMs = 0;

// How hard the carriage pushes on a stop, of all the motor has.
double push() {
    const auto &ossm = rail::ossm;
    const double windUp = ossm.windUpMs > 0 ? pressingMs / ossm.windUpMs : 0;
    return std::min(1.0, std::max(ossm.pressMm() / 1.5, windUp));
}

double rise() {
    const auto &ossm = rail::ossm;
    const auto &stop = ossm.targetMm < ossm.carriageMm ? ossm.far : ossm.home;
    const double pressing = push() * stop.boardPercent * (stop.shows ? stop.shows(pressingMs) : 1);
    const bool rough = ossm.roughEveryMm > 0 && std::fabs(speedMmS) > 20 &&
                       std::fabs(std::remainder(ossm.carriageMm, ossm.roughEveryMm)) < 0.2;
    const bool stiff = ossm.carriageMm > ossm.stiff.fromMm && ossm.carriageMm < ossm.stiff.toMm;
    const double friction = std::fabs(speedMmS) > 1 ? ossm.stiff.boardPercent : ossm.stiff.atRestPercent;
    return std::max({pressing, axis.isRunning() ? 0.6 : 0.0, rough ? 12.0 : 0.0,
                     stiff ? friction : 0.0});
}

void tick() {
    auto &ossm = rail::ossm;
    now += 1;
    const double movedMm = axis.tick() / stepsPerMm;
    const bool wasPressing = ossm.pressMm() > 0;
    if (ossm.motorPowered) {
        ossm.targetMm += movedMm;
        ossm.carriageMm = std::clamp(ossm.targetMm, ossm.far.atMm, ossm.home.atMm);
    } else {
        ossm.targetMm = ossm.carriageMm;  // forgotten
    }
    speedMmS += ((ossm.motorPowered ? movedMm : 0) / tickS - speedMmS) / 10;
    pressingMs = ossm.pressMm() > 0 ? pressingMs + 1 : 0;
    ossm.longestPressMs = std::max(ossm.longestPressMs, pressingMs);
    if (ossm.pressMm() > 0 && !wasPressing)
        ossm.fastestArrivalMmS = std::max(ossm.fastestArrivalMmS, std::fabs(speedMmS));
    if (!ossm.hat || !ossm.servoAnswers || !ossm.motorPowered || std::fmod(now, 20) != 0) return;
    if (millis() - atMs > ossmHatFreshnessMs) ++continuity;
    atMs = millis();
    ++sequence;
    servoAmps = push() * (ossm.targetMm < ossm.carriageMm ? ossm.far : ossm.home).servoAmps;
}

struct Task {
    std::function<void()> body;
    double wakeAt;
    bool ended = false;
    std::condition_variable turn;
    std::thread thread;
};
std::mutex turns;
std::vector<std::unique_ptr<Task>> tasks;
Task *running = nullptr;
bool ending = false;
thread_local Task *self = nullptr;

// Hands the turn to the task that wakes first.
void handOver() {
    running = nullptr;
    for (auto &task : tasks)
        if (!task->ended && (running == nullptr || task->wakeAt < running->wakeAt)) running = task.get();
    if (running == nullptr) return;
    while (now < running->wakeAt) tick();
    running->turn.notify_one();
}

}  // namespace

namespace rail {

Ossm ossm;
std::string state = "menu";

double Ossm::pressMm() const { return std::fabs(targetMm - carriageMm); }
double nowMs() { return now; }

void startTask(std::function<void()> body) {
    std::lock_guard<std::mutex> lock(turns);
    tasks.push_back(std::make_unique<Task>());
    Task *task = tasks.back().get();
    task->body = std::move(body);
    task->wakeAt = now;
    task->thread = std::thread([task] {
        self = task;
        std::unique_lock<std::mutex> mine(turns);
        task->turn.wait(mine, [task] { return running == task; });
        mine.unlock();
        try {
            if (!ending) task->body();
        } catch (const TaskEnds &) {}
        mine.lock();
        task->ended = true;
        handOver();
    });
}

void waitMs(uint32_t ms) {
    std::unique_lock<std::mutex> lock(turns);
    Task *task = self;
    task->wakeAt = now + ms;
    handOver();
    task->turn.wait(lock, [task] { return running == task; });
    if (ending) throw TaskEnds{};
}

void run(std::function<void()> first) {
    startTask([first] { first(); ending = true; });
    {
        std::lock_guard<std::mutex> lock(turns);
        handOver();
    }
    for (size_t i = 0; i < tasks.size(); ++i) tasks[i]->thread.join();
}

}  // namespace rail

// ------------------------------------------------- the board

int analogRead(int pin) {
    if (pin != Pins::Driver::currentSensorPin) return 0;
    ++rail::ossm.sensorReads;
    return static_cast<int>(std::lround((45 + rise()) * 40.96));
}
int digitalRead(int pin) { return pin == Pins::Driver::motorEnablePin && motorOff ? HIGH : LOW; }
void digitalWrite(int pin, int level) {
    if (pin == Pins::Driver::motorEnablePin) motorOff = level == HIGH;
}
RailGpio GPIO;
void RailGpio::SetHigh::operator=(uint32_t pins) {
    if (pins & (1UL << Pins::Driver::motorEnablePin)) motorOff = true;
}

void railLog(const char *format, ...) {
    static const bool wanted = std::getenv("OSSM_RAIL_LOG") != nullptr;
    if (!wanted) return;
    va_list values;
    va_start(values, format);
    std::vprintf(format, values);
    va_end(values);
}

MotionAxis *stepper = &axis;
StepperFrame stepperFrame = StepperFrame::Native;
void stepperTranslateFrame(StepperFrame to) { stepperFrame = to; }
bool motorPulsesPlanned() { return axis.planning(); }

// ------------------------------------------------- the servo, through a HAT

namespace {
bool answered(uint32_t withinMs) {
    return rail::ossm.hat && sequence != 0 && millis() - atMs <= withinMs;
}
}  // namespace

bool ossmHatDetected() { return rail::ossm.hat; }
bool readOssmHatTelemetry(OssmHatTelemetry &out) {
    if (!answered(ossmHatFreshnessMs)) return false;
    out = OssmHatTelemetry{};
    out.positionCounts = static_cast<int32_t>(std::lround(rail::ossm.carriageMm * countsPerMm));
    out.currentAmps = static_cast<float>(servoAmps);
    out.voltageVolts = 24;
    out.alarm = rail::ossm.alarm;
    out.updatedAtMs = atMs;
    out.sequence = sequence;
    out.continuity = continuity;
    return true;
}
bool readOssmHatDriveConfig(OssmHatDriveConfig &out) {
    if (!answered(ossmHatFreshnessMs)) return false;
    out = OssmHatDriveConfig{};
    const auto error = static_cast<uint32_t>(static_cast<int32_t>(
        std::lround((rail::ossm.targetMm - rail::ossm.carriageMm) * countsPerMm)));
    uint8_t *low = out.frame + 3 + 2 * homing_logic::followingErrorRegister;
    low[0] = error >> 8;
    low[1] = error;
    low[2] = error >> 24;
    low[3] = error >> 16;
    out.observedAtMs = atMs;
    out.continuity = continuity;
    return true;
}
void requestOssmHatDriveConfigRead() {}
OssmHatStatus getOssmHatStatus() {
    OssmHatStatus status;
    status.detected = rail::ossm.hat;
    status.fresh = status.startupReady = answered(ossmHatFreshnessMs);
    return status;
}
step_dir_interlock::Observation getOssmHatInterlockObservation() {
    step_dir_interlock::Observation seen;
    seen.hatDetected = rail::ossm.hat;
    seen.receiveOnly = rail::ossm.sharedBus;
    seen.telemetryFresh = answered(ossmHatFreshnessMs);
    seen.controlsFresh = answered(2000);
    seen.modbusEnable = 0;
    return seen;
}
OssmHatRxProgress getOssmHatRxProgress() { return {}; }
ossm_hat_mode::Mode ossmHatBootMode() { return ossm_hat_mode::Mode::Auto; }
bool ossmHatOffForThisBootOnly() { return false; }
namespace driveTuning { bool restoreAndWait(uint32_t) { return true; } }
namespace forceLimit { bool releaseDriveCap(uint32_t) { return true; } }

// ------------------------------------------------- the rest of the firmware

namespace boardSupply { float volts() { return 24; } }
namespace motor {
bool hasHat() { return false; }  // that is the OSSM ALT's
float getCurrent() { return 0; }
}  // namespace motor
namespace UserConfig { std::atomic<float> afterHomingPositionMm{0}; }
namespace Tasks { TaskHandle_t runHomingTaskH = nullptr; }
void feedbackTimingMilestone(feedback_timing::Milestone) {}
void feedbackTimingObserve(uint32_t, bool, uint32_t) {}
void feedbackTimingRefused(uint32_t, uint8_t) {}
void feedbackTimingReportDue() {}
void priorityLoanLook() {}
void restartRest::rodMayMove() {
    if (!rail::ossm.mayMove) rail::ossm.stoodUntilThen = motorOff && !stepper->isRunning();
    rail::ossm.mayMove = true;
}
void logHomeDropped(const char *) {}
CalibrationState calibration;
ErrorState errorState;
SettingPercents settings;

static StateMachine machine;
StateMachine *stateMachine = &machine;

void StateMachine::process_event(const HomingPassDone &event) {
    if (!motorHomingTicketCurrent(event.ticket)) return;
    if (event.pass == 1) {
        homing::startSecondHoming(event.ticket);
    } else if (homing::isStrokeTooShort()) {
        cancelMotorHomingSession();
        rail::state = "error";
    } else {
        completeMotorHomingSession(event.ticket);
        rail::state = homing::beltSlipSeen() ? "beltSlipAlert" : "menu";
    }
}
void StateMachine::process_event(const HomingFailed &event) {
    if (!motorHomingTicketCurrent(event.ticket)) return;
    errorState.set(event.message, event.motorSilent);
    cancelMotorHomingSession();
    rail::state = "error";
}
void StateMachine::process_event(const MotorSafetyFault &) { rail::state = "error"; }
