#include "stall_test.h"

#include "services/ossmHat.h"

#if OSSM_HAT_SERIAL_BACKEND && defined(VERSIONDEV)

#include <Arduino.h>

#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>

#include "constants/Config.h"
#include "constants/Pins.h"
#include "drive_tuning_logic.h"
#include "ossm/state/calibration.h"
#include "ossm/state/state.h"
#include "services/driveTuning.h"
#include "services/forceLimit.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/stepper.h"
#include "services/tasks.h"

namespace stall_test {
namespace {

constexpr int maxCaps = 8;
constexpr int highestCap = 50;  // at 60 the carriage went 3.4 mm past the stop (bench, 2026-12-11)
constexpr uint32_t maxHoldMs = 2500;
constexpr float approachMm = 3.0f;      // depth to start each press from
constexpr float travelMmS = 10.0f;
constexpr float travelMmS2 = 200.0f;
constexpr float pressMmS = 20.0f;
constexpr float pastStopMm = 5.0f;      // command this far behind the stop
constexpr float runawayMm = 1.5f;       // measured this far behind it: stop
constexpr float contactLagMm = 1.0f;    // command ahead of carriage: on the stop
constexpr uint32_t settleMs = 500;      // samples after this count in the summary
constexpr uint32_t restMs = 1500;       // off the stop between caps

struct Job {
    int caps[maxCaps];
    int count;
    uint32_t holdMs;
    uint64_t revision;
};

std::atomic<bool> running{false};
std::atomic<bool> abortAsked{false};

// Depth: mm out from home, positive outwards (native frame counts outwards
// negative). The rear stop is behind home, at -homingOffset.
int32_t toSteps(float depthMm) {
    return -static_cast<int32_t>(std::lround(depthMm * Config::Driver::stepsPerMM));
}
float stopDepthMm() { return -static_cast<float>(Config::Driver::homingOffsetMn) / Config::Driver::stepsPerMM; }
float commandedDepth() { return -static_cast<float>(stepper->getCurrentPosition()) / Config::Driver::stepsPerMM; }
bool measured(float &depthMm, uint32_t &sequence) {
    MotorPositionSample sample;
    if (!readMotorPositionSample(sample)) return false;
    depthMm = -sample.positionMm;
    sequence = sample.sequence;
    return true;
}

class Run {
  public:
    explicit Run(const Job &job) : job_(job) {}

    void go() {
        const char *why = prepare();
        if (why) {
            Serial.printf("RAD_STALL_ERROR %s\n", why);
            if (driveTuning::sessionOwner() == driveTuning::Owner::Lab) driveTuning::endSession(2000);
            return;
        }
        const uint16_t own = driveTuning::original(drive_tuning::outputCapRegister);
        Serial.printf("RAD_STALL_START,caps=%d,holdMs=%lu,own18=%u,stopMm=%.2f\n", job_.count,
                      static_cast<unsigned long>(job_.holdMs), own, stopDepthMm());
        Serial.println("RAD_STALL_COLUMNS cap,tMs,supplyA,duty,volts,rpm,feCounts,depthMm,lagMm");
        for (int i = 0; i < job_.count && ok(); ++i) {
            if (!travel(approachMm)) break;
            uint16_t applied = 0;
            const auto result = driveTuning::set(drive_tuning::outputCapRegister, job_.caps[i] * 10, &applied, 1500);
            if (result != driveTuning::Result::Applied) {
                Serial.printf("RAD_STALL_ERROR cap %d%% %s\n", job_.caps[i], driveTuning::resultName(result));
                continue;
            }
            press(applied);
            if (!travel(approachMm)) break;
            const uint32_t start = millis();
            while (ok() && millis() - start < restMs) vTaskDelay(pdMS_TO_TICKS(20));
        }
        travel(approachMm);
        stop();
        const bool back = driveTuning::endSession(2000);
        Serial.printf("RAD_STALL_DONE,own18Back=%d%s\n", back ? 1 : 0, abortAsked.load() ? ",stopped" : "");
    }

  private:
    Job job_;

    const char *prepare() {
        if (stepper == nullptr) return "no motor";
        if (!forceLimit::available() || getOssmHatBusMode() != OssmHatBusMode::StepDir)
            return "needs an OSSM HAT as the bus's only master, drive on STEP/DIR";
        if (!driveTuning::beginSession(4000, driveTuning::Owner::Lab,
                                       drive_tuning::maskOf(drive_tuning::outputCapRegister)))
            return "drive settings session refused (another owner, or the drive's values unread)";
        if (driveTuning::original(drive_tuning::outputCapRegister) == 0) return "own 0x18 not read";
        if (!motorSafetyBeginNormalOperation(job_.revision)) return motorSafetyReason();
        stepperTranslateFrame(StepperFrame::Native);
        stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
        if (!enableMotorOutputs()) return motorSafetyReason();
        return nullptr;
    }

    bool ok() const {
        return !abortAsked.load() && motorSafetyEventCurrent(job_.revision) && stateMachine->is("menu.idle"_s);
    }

    void command(int32_t target, float speedMmS, float accelMmS2) {
        stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * Config::Driver::stepsPerMM));
        stepper->setAcceleration(static_cast<int32_t>(accelMmS2 * Config::Driver::stepsPerMM));
        stepper->moveToForOwner(target, job_.revision, motorSafetyEventCurrent, false);
    }
    void stop() { stepper->stopMoveForOwner(job_.revision, motorSafetyEventCurrent); }

    bool travel(float depthMm) {
        if (!motorSafetyEventCurrent(job_.revision)) return false;
        command(toSteps(depthMm), travelMmS, travelMmS2);
        const uint32_t start = millis();
        while (stepper->isRunning()) {
            if (!motorSafetyEventCurrent(job_.revision) || millis() - start > 10000) {
                stop();
                return false;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        vTaskDelay(pdMS_TO_TICKS(250));
        return ok();
    }

    // Press the rear stop at the cap that is set, hold `holdMs` from contact,
    // log every new telemetry reading, then come straight off.
    void press(uint16_t capRegister) {
        const int cap = capRegister / 10;
        const float stopMm = stopDepthMm();
        command(toSteps(stopMm - pastStopMm), pressMmS, travelMmS2);
        const uint32_t start = millis();
        uint32_t contactAt = 0, lastSequence = 0;
        double sumA = 0, sumDuty = 0, sumV = 0, sumFe = 0;
        int n = 0;
        for (;;) {
            if (!ok()) break;
            const uint32_t now = millis();
            if (contactAt == 0 && now - start > 3000) {
                Serial.printf("RAD_STALL_ERROR cap %d%% no contact\n", cap);
                break;
            }
            if (contactAt != 0 && now - contactAt >= job_.holdMs) break;
            float depth = 0;
            uint32_t sequence = 0;
            OssmHatTelemetry t;
            if (measured(depth, sequence) && sequence != lastSequence && readOssmHatTelemetry(t)) {
                lastSequence = sequence;
                if (depth < stopMm - runawayMm) {
                    Serial.printf("RAD_STALL_ERROR cap %d%% past the stop (%.2f mm): stopped\n", cap, depth);
                    break;
                }
                const float lag = depth - commandedDepth();  // command behind (deeper in) the carriage
                if (contactAt == 0 && lag > contactLagMm) contactAt = now ? now : 1;
                if (contactAt != 0) {
                    const uint32_t t0 = now - contactAt;
                    Serial.printf("RAD_STALL,%d,%lu,%.4f,%.2f,%.2f,%.1f,%ld,%.2f,%.2f\n", cap,
                                  static_cast<unsigned long>(t0), t.currentAmps, t.outputPercent, t.voltageVolts,
                                  t.speedRpm, static_cast<long>(t.followingErrorKnown ? t.followingErrorCounts : 0),
                                  depth, lag);
                    if (t0 >= settleMs) {
                        sumA += t.currentAmps;
                        sumDuty += t.outputPercent;
                        sumV += t.voltageVolts;
                        sumFe += lag;
                        ++n;
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        stop();
        if (n > 0) {
            const double a = sumA / n, d = sumDuty / n;
            Serial.printf("RAD_STALL_SUMMARY,cap=%d,n=%d,supplyA=%.4f,duty=%.2f,volts=%.2f,lagMm=%.2f,aOverDuty=%.3f\n",
                          cap, n, a, d, sumV / n, sumFe / n, std::fabs(d) > 1 ? a / (std::fabs(d) / 100.0) : NAN);
        }
    }
};

void task(void *parameter) {
    auto *job = static_cast<Job *>(parameter);
    {
        Run run(*job);
        run.go();
    }
    delete job;
    running = false;
    vTaskDelete(nullptr);
}

}  // namespace

bool consoleCommand(const char *command) {
    if (strncmp(command, "stalltest", 9) != 0 || (command[9] != '\0' && command[9] != ' ')) return false;
    const char *rest = command + 9;
    while (*rest == ' ') ++rest;
    if (strcmp(rest, "stop") == 0) {
        abortAsked = true;
        Serial.println(running.load() ? "RAD_STALL_STOPPING" : "RAD_STALL_IDLE");
        return true;
    }
    if (running.load()) {
        Serial.println("RAD_STALL_ERROR already running");
        return true;
    }
    if (!stateMachine->is("menu.idle"_s) || !calibration.isHomed) {
        Serial.println("RAD_STALL_ERROR run from the menu, homed");
        return true;
    }
    auto *job = new (std::nothrow) Job{};
    if (!job) return true;
    job->holdMs = 2000;
    constexpr int defaults[] = {20, 35, highestCap};
    if (*rest == '\0') {
        for (int c : defaults) job->caps[job->count++] = c;
    } else {
        char *at = const_cast<char *>(rest);
        while (job->count < maxCaps) {
            const long cap = strtol(at, &at, 10);
            if (cap < 5 || cap > highestCap) {
                Serial.println("RAD_STALL_ERROR caps are whole percents, 5 to 50 (bench, 2026-12-11: at 60 the carriage went 3.4 mm past the stop)");
                delete job;
                return true;
            }
            job->caps[job->count++] = static_cast<int>(cap);
            if (*at != ',') break;
            ++at;
        }
        while (*at == ' ') ++at;
        if (*at) {
            const long hold = strtol(at, nullptr, 10);
            if (hold < 200 || hold > static_cast<long>(maxHoldMs)) {
                Serial.println("RAD_STALL_ERROR holdMs 200 to 2500");
                delete job;
                return true;
            }
            job->holdMs = static_cast<uint32_t>(hold);
        }
    }
    job->revision = getMotorSafetyStatus().controlRevision;
    abortAsked = false;
    running = true;
    if (!Tasks::startOperation(task, "stallTest", 6 * configMINIMAL_STACK_SIZE, nullptr, job,
                               Tasks::operationTaskCore, 2)) {
        running = false;
        delete job;
        Serial.println("RAD_STALL_ERROR no task");
    }
    return true;
}

}  // namespace stall_test

#else

namespace stall_test {
bool consoleCommand(const char *) { return false; }
}  // namespace stall_test

#endif
