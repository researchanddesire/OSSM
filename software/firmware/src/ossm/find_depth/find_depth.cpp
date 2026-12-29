#include "find_depth.h"

#include <Arduino.h>
#include <esp_log.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "constants/Pins.h"
#include "homing_logic.h"
#include "ossm/Events.h"
#include "ossm/pages/health.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/driveGuard.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/stiffness.h"
#include "services/tasks.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace find_depth {
namespace {

using namespace auto_depth;
// Hides the global ::Config (constants/Config.h) inside this file.
using Config = auto_depth::Config;

constexpr const char *tag = "FindDepth";
constexpr float slackCapPercent = 1.0f;  // the least 0x18 has: no push
constexpr size_t maxRepeat = 20;

portMUX_TYPE configMux = portMUX_INITIALIZER_UNLOCKED;
Config sharedConfig;
Config configNow() {
    portENTER_CRITICAL(&configMux);
    const Config copy = sharedConfig;
    portEXIT_CRITICAL(&configMux);
    return copy;
}

std::atomic<uint32_t> pressCount{0};
std::atomic<bool> leaveAsked{false};
std::atomic<bool> taskRunning{false};
std::atomic<float> marginNow{10.0f};
std::atomic<uint8_t> repeatAsked{0};

portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
Status shared;
// What play modes take; kept across modes until forgotten or re-homed to
// another rail. RAM only.
portMUX_TYPE foundMux = portMUX_INITIALIZER_UNLOCKED;
Found kept;

void publish(const Status &status) {
    portENTER_CRITICAL(&statusMux);
    shared = status;
    portEXIT_CRITICAL(&statusMux);
}

Found foundNow() {
    portENTER_CRITICAL(&foundMux);
    const Found copy = kept;
    portEXIT_CRITICAL(&foundMux);
    return copy;
}

void keep(const Found &found) {
    portENTER_CRITICAL(&foundMux);
    kept = found;
    portEXIT_CRITICAL(&foundMux);
}

struct Start {
    uint32_t screen;
    uint64_t revision;
};

bool inMode(uint64_t revision) {
    return motorSafetyEventCurrent(revision) &&
           (stateMachine->is("findDepth"_s) || stateMachine->is("findDepth.idle"_s));
}

// Millimetres out from home, positive outwards (the native frame counts
// outwards negative), as in the constant-pressure hold.
int32_t toSteps(float depthMm) {
    return -static_cast<int32_t>(std::lround(depthMm * ::Config::Driver::stepsPerMM));
}
float commandedDepth() { return -static_cast<float>(stepper->getCurrentPosition()) / ::Config::Driver::stepsPerMM; }
bool measuredDepth(float &depthMm) {
    MotorPositionSample sample;
    if (!readMotorPositionSample(sample)) return false;
    depthMm = -sample.positionMm;
    return true;
}

float railNow() {
    const float rail = calibration.measuredStrokeSteps / ::Config::Driver::stepsPerMM;
    return rail < 0 ? -rail : rail;
}

void fillDepths(Status &s, const Config &config) {
    s.found = foundNow();
    s.railMm = railNow();
    if (appliesTo(s.found, s.railMm, config)) {
        s.depthMm = depthMm(s.found.contactMm, s.found.marginMm, config);
        s.strokeEnginePercent = depthPercentFrom(s.found, Target::StrokeEngine, s.railMm, config);
        s.streamingPercent = depthPercentFrom(s.found, Target::Streaming, s.railMm, config);
    } else {
        s.depthMm = s.strokeEnginePercent = s.streamingPercent = NAN;
    }
}

class Mode {
  public:
    Mode(uint32_t screen, uint64_t revision) : screen_(screen), revision_(revision) {}
    void run();

  private:
    uint32_t screen_;
    uint64_t revision_;
    Config config_;
    Status status_;
    float railMm_ = 0;
    Phase phase_ = Phase::Ready;
    uint32_t seenPresses_ = pressCount.load();
    pressure_hold::ContactDetector contact_;
    uint32_t approachStartMs_ = 0;
    float repeatContacts_[maxRepeat] = {};
    size_t repeatCount_ = 0;
    uint32_t nextRepeatAtMs_ = 0;
    float shownMargin_ = -1;
    uint32_t drawnAtMs_ = 0;
    char lastPage_[6][24] = {};

    bool here() const { return inMode(revision_); }
    bool prepare();
    void finish() {
        forceLimit::endPressureCap(slackCapPercent);
        status_.running = false;
        status_.phase = phase_;
        publish(status_);
    }
    void command(float depthMm, float speedMmS, float accelMmS2) {
        const float low = 0.0f;
        const float high = approachEndMm(railMm_, config_);
        depthMm = clampf(depthMm, low, high);
        stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * ::Config::Driver::stepsPerMM));
        stepper->setAcceleration(static_cast<int32_t>(accelMmS2 * ::Config::Driver::stepsPerMM));
        const int8_t result = stepper->moveToForOwner(toSteps(depthMm), revision_, motorSafetyEventCurrent, false);
        if (result != 0) Serial.printf("FINDDEPTH,move,refused=%d,to=%.2f\n", result, depthMm);
    }
    void stop() { stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent); }
    bool waitStopped(uint32_t timeoutMs) {
        const uint32_t start = millis();
        while (stepper->isRunning()) {
            if (!motorSafetyEventCurrent(revision_) || millis() - start > timeoutMs) return false;
            vTaskDelay(pdMS_TO_TICKS(5));
        }
        return true;
    }
    float approachCap() const {
        const auto limit = forceLimit::status();
        return approachCapPercent(config_, limit.ownCapPercent, forceLimit::forceReading().volts);
    }
    void touch();
    void stepApproach(uint32_t now);
    bool confirm(float &lagMm);
    void retract(Phase then);
    void abort(Abort reason);
    void handleMargin();
    void draw(bool force);
};

bool Mode::prepare() {
    if (!motorSafetyEventCurrent(revision_)) return false;
    if (!motorSafetyBeginNormalOperation(revision_)) {
        stateMachine->process_event(MotorSafetyFault{revision_});
        return false;
    }
    stepperTranslateFrame(StepperFrame::Native);
    stepper->setDirectionPin(Pins::Driver::motorDirectionPin, false);
    if (!motorSafetyEventCurrent(revision_) || !enableMotorOutputs()) {
        stateMachine->process_event(MotorSafetyFault{revision_});
        return false;
    }
    railMm_ = railNow();
#if OSSM_HAT_SERIAL_BACKEND
    const bool busOwned = getOssmHatBusMode() == OssmHatBusMode::StepDir;
#else
    const bool busOwned = false;
#endif
    float depth = 0;
    if (!busOwned || !measuredDepth(depth) || !forceLimit::armPressureCap()) {
        phase_ = Phase::Unavailable;
        Serial.printf("FINDDEPTH,unavailable,bus=%d,measured=%d\n", busOwned ? 1 : 0, measuredDepth(depth) ? 1 : 0);
        return false;
    }
    // Low from the start: nothing in this mode pushes at the servo's own cap.
    forceLimit::setPressureCapPercent(approachCap());
    Serial.printf("FINDDEPTH,session,rail=%.1f,cap=%.1f,own=%.1f\n", railMm_, approachCap(),
                  forceLimit::status().ownCapPercent);
    return true;
}

void Mode::abort(Abort reason) {
    status_.lastAbort = reason;
    Serial.printf("FINDDEPTH,abort,reason=%s,at=%.2f\n", abortName(reason), commandedDepth());
    retract(reason == Abort::NoContact ? Phase::NoContact : Phase::Aborted);
    repeatAsked = 0;
}

// Back off from where the carriage is (the contact point, when there is
// one) with the cap low. Bounded: a carriage that cannot get there in time
// is left where it is, with the cap low.
void Mode::retract(Phase then) {
    forceLimit::setPressureCapPercent(approachCap());
    phase_ = Phase::Retracting;
    status_.phase = phase_;
    publish(status_);
    const float from = std::isfinite(status_.contactMm) && then == Phase::Found ? status_.contactMm : commandedDepth();
    const float to = retractTargetMm(from, railMm_, config_);
    if (motorSafetyEventCurrent(revision_)) {
        stop();
        waitStopped(1000);
        command(to, config_.retractMmS, config_.retractMmS2);
        const uint32_t start = millis();
        const float distance = std::fabs(commandedDepth() - to) + 20.0f;
        const uint32_t limit = static_cast<uint32_t>(1000.0f * distance / config_.retractMmS) + 500;
        while (stepper->isRunning() && motorSafetyEventCurrent(revision_) && millis() - start < limit)
            vTaskDelay(pdMS_TO_TICKS(5));
    }
    Serial.printf("FINDDEPTH,retracted,to=%.2f,now=%.2f\n", to, commandedDepth());
    phase_ = then;
}

void Mode::touch() {
    // Stiffness writes its gains once the carriage rests; a touch measures
    // with the gains play will use, so wait for them (bounded).
    const uint32_t waitFrom = millis();
    while (here() && millis() - waitFrom < 2000) {
        const auto st = stiffness::status();
        if (!st.pending && !st.waitingForRest) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    const float cap = approachCap();
    status_.capPercent = cap;
    forceLimit::setPressureCapPercent(cap);
    const uint32_t capFrom = millis();
    while (!forceLimit::pressureCapInForce()) {
        if (!here() || millis() - capFrom > 1500) {
            abort(Abort::Cap);
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    // Left by now: nothing starts, and the next pass ends the mode.
    if (leaveAsked.load()) return;
    status_.contactMm = status_.lagMm = status_.measuredMm = status_.targetAtStopMm = NAN;
    status_.contactCause = pressure_hold::ContactCause::None;
    status_.disagree = false;
    status_.lagFresh = false;
    status_.lastAbort = Abort::None;
    ++status_.touches;
    phase_ = Phase::Approach;
    approachStartMs_ = millis();
    contact_.start(approachStartMs_);
    const float end = approachEndMm(railMm_, config_);
    Serial.printf("FINDDEPTH,approach,from=%.2f,to=%.2f,mmS=%.1f,cap=%.1f,stiffness=%d,lagScale=%.2f\n",
                  commandedDepth(), end, config_.approachMmS, cap, stiffness::status().percent,
                  stiffness::status().lagScale);
    command(end, config_.approachMmS, config_.approachMmS2);
}

void Mode::stepApproach(uint32_t now) {
    const auto limit = forceLimit::status();
    const auto reading = forceLimit::forceReading();
    pressure_hold::ContactReading in;
    in.sequence = reading.sequence;
    in.nowMs = now;
    in.lagMm = limit.lagMm;
    in.speedMmS = config_.approachMmS;
    in.lagScale = stiffness::status().lagScale;
    in.held = limit.pressing;
    in.forcePercent = static_cast<float>(reading.percent);
    // The drive's own speed reading: lag counts as contact only once the
    // carriage has stopped (ContactDetector), as in the pressure hold.
    if (reading.available && std::isfinite(reading.speedRpm))
        in.measuredSpeedMmS = reading.speedRpm / 60.0f *
                              static_cast<float>(::Config::Driver::pulleyToothCount * ::Config::Driver::beltPitchMm);
    if (contact_.sample(in, config_.contact)) {
        stop();
        status_.contactCause = contact_.cause();
        status_.contactForcePercent = static_cast<float>(reading.percent);
        status_.contactLagMm = limit.lagMm;
        status_.approachMs = static_cast<int32_t>(now - approachStartMs_) > 0 ? now - approachStartMs_ : 0;
        ++status_.contacts;
        Serial.printf("FINDDEPTH,contact,cause=%s,commanded=%.2f,lag=%.2f,force=%d,speed=%.1f,allow=%.2f,ms=%u\n",
                      pressure_hold::contactCauseName(status_.contactCause), commandedDepth(), limit.lagMm,
                      reading.percent, in.measuredSpeedMmS,
                      pressure_hold::ContactDetector::allowanceMm(config_.approachMmS, in.lagScale, config_.contact),
                      static_cast<unsigned>(status_.approachMs));
        phase_ = Phase::Confirm;
        return;
    }
    if (!stepper->isRunning()) abort(Abort::NoContact);
}

// The settled following error at contact, in millimetres along the
// extension (target less carriage), from a full read taken settleMs after
// the target stopped (homing's settledFollowingError).
bool Mode::confirm(float &lagMm) {
#if OSSM_HAT_SERIAL_BACKEND
    if (!waitStopped(1000)) return false;
    const uint32_t since = millis();
    uint32_t askedAt = 0;
    bool asked = false;
    while (millis() - since < config_.settleMs + config_.confirmWaitMs) {
        if (!here()) return false;
        OssmHatDriveConfig cfg;
        if (readOssmHatDriveConfig(cfg)) {
            const uint32_t after = cfg.observedAtMs - since;
            if (after >= config_.settleMs && after < 0x80000000U) {
                const uint8_t *words = cfg.frame + 3 + 2 * homing_logic::followingErrorRegister;
                const int32_t counts = homing_logic::followingErrorCounts(
                    static_cast<uint16_t>((words[0] << 8) | words[1]), static_cast<uint16_t>((words[2] << 8) | words[3]));
                // Native pulses count the encoder up and the native frame
                // counts outwards negative: along the extension the error
                // turns round.
                lagMm = -static_cast<float>(counts / (::Config::Hat::countsPerPulse * ::Config::Driver::stepsPerMM));
                return true;
            }
        }
        const uint32_t now = millis();
        if (now - since >= config_.settleMs && (!asked || now - askedAt >= 100)) {
            requestOssmHatDriveConfigRead();
            asked = true;
            askedAt = now;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
#else
    (void)lagMm;
#endif
    return false;
}

void Mode::handleMargin() {
    const uint32_t click = encoderClick.snapshot();
    if (!encoderClick.unchangedAndIdle(click)) return;
    const float margin = marginNow.load();
    if (margin != shownMargin_) {
        encoder.setEncoderValue(static_cast<long>(margin));
        shownMargin_ = margin;
        return;
    }
    const float turned = clampMargin(static_cast<float>(encoder.readEncoder()), config_);
    if (encoderClick.unchangedAndIdle(click) && here() && turned != margin) {
        marginNow = turned;
        shownMargin_ = turned;
    }
}

void Mode::draw(bool force) {
    const uint32_t now = millis();
    if (!force && now - drawnAtMs_ < 100) return;
    char lines[6][24] = {};
    char header[24] = {};
    driveGuard::headerText(header, sizeof(header));
    snprintf(lines[0], sizeof(lines[0]), "%s", header[0] ? header : "Find Depth");
    switch (phase_) {
        case Phase::Ready: snprintf(lines[1], sizeof(lines[1]), "Press to touch"); break;
        case Phase::Approach: snprintf(lines[1], sizeof(lines[1]), "Finding contact..."); break;
        case Phase::Confirm: snprintf(lines[1], sizeof(lines[1]), "Contact"); break;
        case Phase::Retracting: snprintf(lines[1], sizeof(lines[1]), "Retracting"); break;
        case Phase::Found: snprintf(lines[1], sizeof(lines[1]), "Found %.0fmm", status_.contactMm); break;
        case Phase::NoContact: snprintf(lines[1], sizeof(lines[1]), "No contact found"); break;
        case Phase::Aborted: snprintf(lines[1], sizeof(lines[1]), "Stopped: %s", abortName(status_.lastAbort)); break;
        case Phase::Unavailable: snprintf(lines[1], sizeof(lines[1]), "Not available"); break;
    }
    snprintf(lines[2], sizeof(lines[2]), ">Margin %4.0f mm", marginNow.load());
    if (std::isfinite(status_.depthMm)) {
        snprintf(lines[3], sizeof(lines[3]), "Depth  %4.0f mm", status_.depthMm);
        snprintf(lines[4], sizeof(lines[4]), "SE %2.0f%% Stream %2.0f%%", status_.strokeEnginePercent,
                 status_.streamingPercent);
    } else {
        snprintf(lines[3], sizeof(lines[3]), "Depth  not set");
    }
    snprintf(lines[5], sizeof(lines[5]), "Force %3d%% Lag %4.1f", status_.forcePercent, status_.liveLagMm);
    if (!force && memcmp(lines, lastPage_, sizeof(lines)) == 0) return;
    if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return;
    if (here() && ownsScreen(screen_)) {
        u8g2_t *u8g2 = display.getU8g2();
        ui::clearPage(u8g2, true, true);
        u8g2_SetMaxClipWindow(u8g2);
        u8g2_SetDrawColor(u8g2, 1);
        u8g2_SetFont(u8g2, u8g2_font_helvB08_tf);
        u8g2_DrawUTF8(u8g2, 0, 9, lines[0]);
        u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
        for (int i = 1; i < 6; ++i) u8g2_DrawStr(u8g2, 0, 9 + 11 * i, lines[i]);
        flushDisplay();
        memcpy(lastPage_, lines, sizeof(lines));
        drawnAtMs_ = now;
    }
    xSemaphoreGive(displayMutex);
}

void Mode::run() {
    config_ = configNow();
    status_ = Status{};
    status_.running = true;
    encoder.setBoundaries(0, static_cast<long>(config_.maxMarginMm), false);
    encoder.setAcceleration(0);
    showHeaderIcons = false;
    if (!prepare()) {
        finish();
        draw(true);
        const uint32_t start = millis();
        while (here() && millis() - start < 2500) vTaskDelay(pdMS_TO_TICKS(20));
        if (here()) stateMachine->process_event(FindDepthLeft{revision_});
        return;
    }
    ScreenPacer pacer;
    bool postLeft = true;
    while (here()) {
        displayStats::loop();
        const uint32_t now = millis();
        config_ = configNow();
        if (!motorSafetyCanEnableOutputs()) break;
        const bool moving = phase_ == Phase::Approach || phase_ == Phase::Confirm;

        if (leaveAsked.load()) {
            if (moving) {
                status_.lastAbort = Abort::Leave;
                retract(Phase::Aborted);
            }
            stop();
            break;
        }
        const driveGuard::Stop guardStop = driveGuard::takeStop();
        if (guardStop != driveGuard::Stop::None) {
            if (moving) abort(Abort::Guard);
            driveGuard::putBackStop(guardStop);
            if (!pages::endPlayForDriveGuard()) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            postLeft = false;
            break;
        }
        const auto reading = forceLimit::forceReading();
        const auto limit = forceLimit::status();
        status_.forcePercent = reading.percent;
        status_.liveLagMm = limit.lagMm;
        status_.held = limit.pressing;
        if (moving && pressure_hold::telemetryLost(reading.available, reading.atMs, now, config_.contact))
            abort(Abort::Telemetry);

        // A press, or the next touch of a repeat.
        const uint32_t presses = pressCount.load();
        const bool pressed = presses != seenPresses_;
        seenPresses_ = presses;
        const uint8_t repeat = repeatAsked.load();
        if (repeat > 0 && repeatCount_ == 0 && status_.repeatLeft == 0) {
            // A new repeat run.
            status_.repeatLeft = repeat;
            repeatCount_ = 0;
            nextRepeatAtMs_ = now;
        }
        const bool idle = phase_ == Phase::Ready || phase_ == Phase::Found || phase_ == Phase::NoContact ||
                          phase_ == Phase::Aborted;
        if (idle && (pressed || (status_.repeatLeft > 0 && now >= nextRepeatAtMs_))) {
            if (!pressure_hold::telemetryLost(reading.available, reading.atMs, now, config_.contact)) touch();
            else Serial.println("FINDDEPTH,refused,telemetry");
        }

        // A fresh clock: touch() may have stamped the approach's start after
        // `now` was read, and every age here is taken from millis().
        if (phase_ == Phase::Approach) stepApproach(millis());
        if (phase_ == Phase::Confirm) {
            const float target = commandedDepth();
            float lag = NAN;
            const bool fresh = confirm(lag);
            float measured = NAN;
            measuredDepth(measured);
            // Settled target (the stop ramps a little past where contact fired).
            status_.targetAtStopMm = commandedDepth();
            status_.lagFresh = fresh;
            status_.lagMm = fresh ? lag : NAN;
            status_.measuredMm = measured;
            const float byError = contactPointMm(status_.targetAtStopMm, status_.lagMm, NAN);
            status_.disagree = std::isfinite(byError) && std::isfinite(measured) &&
                               std::fabs(byError - measured) > config_.disagreeMm;
            // The following error is taken unless it disagrees with the
            // measured position (a sign the bench has not confirmed yet).
            status_.contactMm = status_.disagree ? measured : contactPointMm(status_.targetAtStopMm, status_.lagMm, measured);
            Serial.printf("FINDDEPTH,confirm,target=%.2f,stopAt=%.2f,lag=%.2f,fresh=%d,measured=%.2f,byError=%.2f,"
                          "disagree=%d,contact=%.2f\n",
                          target, status_.targetAtStopMm, std::isfinite(status_.lagMm) ? status_.lagMm : -99.0f,
                          fresh ? 1 : 0, std::isfinite(measured) ? measured : -1.0f,
                          std::isfinite(byError) ? byError : -1.0f, status_.disagree ? 1 : 0,
                          std::isfinite(status_.contactMm) ? status_.contactMm : -1.0f);
            if (tooShallow(status_.contactMm, config_)) {
                status_.contactMm = NAN;
                abort(Abort::TooShallow);
            } else {
                Found found;
                found.valid = true;
                found.contactMm = status_.contactMm;
                found.marginMm = marginNow.load();
                found.railMm = railMm_;
                keep(found);
                retract(Phase::Found);
                fillDepths(status_, config_);
                Serial.printf("FINDDEPTH,found,contact=%.2f,margin=%.0f,depth=%.2f,se=%.0f,stream=%.0f,rail=%.1f\n",
                              found.contactMm, found.marginMm, status_.depthMm, status_.strokeEnginePercent,
                              status_.streamingPercent, railMm_);
                if (status_.repeatLeft > 0) {
                    if (repeatCount_ < maxRepeat) repeatContacts_[repeatCount_++] = found.contactMm;
                    status_.spread = spreadOf(repeatContacts_, repeatCount_);
                    --status_.repeatLeft;
                    nextRepeatAtMs_ = millis() + 500;
                    Serial.printf("FINDDEPTH,repeat,n=%u,mean=%.2f,range=%.2f,sd=%.2f,left=%u\n",
                                  static_cast<unsigned>(status_.spread.count), status_.spread.meanMm,
                                  status_.spread.rangeMm, status_.spread.sdMm,
                                  static_cast<unsigned>(status_.repeatLeft));
                    if (status_.repeatLeft == 0) {
                        repeatAsked = 0;
                        repeatCount_ = 0;
                    }
                }
            }
        }
        if (status_.lastAbort != Abort::None && status_.lastAbort != Abort::Leave && status_.repeatLeft > 0) {
            status_.repeatLeft = 0;
            repeatCount_ = 0;
        }

        // The margin moved: the kept depth follows.
        Found found = foundNow();
        const float margin = marginNow.load();
        if (found.valid && found.marginMm != margin) {
            found.marginMm = margin;
            keep(found);
        }
        status_.marginMm = margin;
        fillDepths(status_, config_);
        status_.phase = phase_;
        status_.commandedMm = commandedDepth();
        float measured = NAN;
        status_.liveMeasuredMm = measuredDepth(measured) ? measured : NAN;
        publish(status_);

        handleMargin();
        draw(false);
        pacer.wait();
    }
    finish();
    leaveAsked = false;
    if (postLeft && here()) stateMachine->process_event(FindDepthLeft{revision_});
}

void modeTask(void *parameter) {
    const Start start = *static_cast<Start *>(parameter);
    delete static_cast<Start *>(parameter);
    for (int i = 0; i < 300 && taskRunning.exchange(true); ++i) vTaskDelay(pdMS_TO_TICKS(10));
    {
        auto *mode = new (std::nothrow) Mode(start.screen, start.revision);
        if (mode) {
            mode->run();
            delete mode;
        } else {
            ESP_LOGE(tag, "No memory for the mode");
            forceLimit::setPressureCapPercent(slackCapPercent);
        }
    }
    taskRunning = false;
    vTaskDelete(nullptr);
}

uint32_t streamIntervalMs = 0;
uint32_t streamedAtMs = 0;

float orMinus(float v) { return std::isfinite(v) ? v : -1.0f; }

void announce() {
    Status s = status();
    const Config config = configNow();
    fillDepths(s, config);
    Serial.printf(
        "RAD_FINDDEPTH {\"running\":%s,\"phase\":\"%s\",\"lastAbort\":\"%s\",\"contactCause\":\"%s\","
        "\"capPercent\":%.1f,\"railMm\":%.1f,\"marginMm\":%.0f,\"targetAtStopMm\":%.2f,\"lagMm\":%.2f,"
        "\"lagFresh\":%s,\"measuredMm\":%.2f,\"contactMm\":%.2f,\"disagree\":%s,\"contactForce\":%.0f,"
        "\"contactLagMm\":%.2f,\"approachMs\":%u,\"found\":%s,\"foundContactMm\":%.2f,\"depthMm\":%.2f,"
        "\"strokeEngineDepth\":%.0f,\"streamingDepth\":%.0f,\"touches\":%u,\"contacts\":%u,\"repeatLeft\":%u,"
        "\"repeatN\":%u,\"repeatMeanMm\":%.2f,\"repeatRangeMm\":%.2f,\"repeatSdMm\":%.2f}\n",
        s.running ? "true" : "false", phaseName(s.phase), abortName(s.lastAbort),
        pressure_hold::contactCauseName(s.contactCause), orMinus(s.capPercent), s.railMm, marginNow.load(),
        orMinus(s.targetAtStopMm), std::isfinite(s.lagMm) ? s.lagMm : -99.0f, s.lagFresh ? "true" : "false",
        orMinus(s.measuredMm), orMinus(s.contactMm), s.disagree ? "true" : "false", orMinus(s.contactForcePercent),
        std::isfinite(s.contactLagMm) ? s.contactLagMm : -99.0f, static_cast<unsigned>(s.approachMs),
        appliesTo(s.found, s.railMm, config) ? "true" : "false", orMinus(s.found.contactMm), orMinus(s.depthMm),
        orMinus(s.strokeEnginePercent), orMinus(s.streamingPercent), static_cast<unsigned>(s.touches),
        static_cast<unsigned>(s.contacts), static_cast<unsigned>(s.repeatLeft),
        static_cast<unsigned>(s.spread.count), orMinus(s.spread.meanMm), orMinus(s.spread.rangeMm),
        orMinus(s.spread.sdMm));
}

#if defined(VERSIONDEV)
bool setConfig(const char *name, float value) {
    portENTER_CRITICAL(&configMux);
    Config &c = sharedConfig;
    bool known = true;
    if (strcmp(name, "cap") == 0) c.capOverridePercent = value <= 0 ? NAN : clampf(value, 6, 25);
    else if (strcmp(name, "mmS") == 0) c.approachMmS = clampf(value, 2, 40);
    else if (strcmp(name, "contactLag") == 0) c.contact.contactLagMm = clampf(value, 0.3f, 10);
    else if (strcmp(name, "contactForce") == 0) c.contact.contactForcePercent = clampf(value, 5, 100);
    else if (strcmp(name, "contactReadings") == 0) c.contact.contactReadings = static_cast<uint8_t>(clampf(value, 1, 20));
    else if (strcmp(name, "ignoreMs") == 0) c.contact.ignoreFirstMs = static_cast<uint32_t>(clampf(value, 0, 3000));
    else if (strcmp(name, "minContact") == 0) c.minContactMm = clampf(value, 0, 100);
    else if (strcmp(name, "settleMs") == 0) c.settleMs = static_cast<uint32_t>(clampf(value, 50, 1000));
    else if (strcmp(name, "retract") == 0) c.retractMm = clampf(value, 2, 100);
    else if (strcmp(name, "disagree") == 0) c.disagreeMm = clampf(value, 0.2f, 20);
    else known = false;
    portEXIT_CRITICAL(&configMux);
    return known;
}
#endif

}  // namespace

void start() {
    leaveAsked = false;
    auto *context = new (std::nothrow) Start{claimScreen(), getMotorSafetyStatus().controlRevision};
    if (!context) return;
    if (!Tasks::startOperation(modeTask, "findDepthTask", 6 * configMINIMAL_STACK_SIZE, nullptr, context,
                               Tasks::operationTaskCore, 2)) {
        delete context;
        forceLimit::setPressureCapPercent(slackCapPercent);
    }
}

void press() { pressCount.fetch_add(1); }

void forget() {
    keep(Found{});
    Serial.println("FINDDEPTH,forgotten");
}

void leave() {
    forceLimit::setPressureCapPercent(slackCapPercent);
    leaveAsked = true;
}

bool leaving() { return leaveAsked.load(); }

bool takeDepthPercent(Target target, float railMm, float &depthPercent) {
    const float percent = depthPercentFrom(foundNow(), target, railMm, configNow());
    if (!std::isfinite(percent)) return false;
    depthPercent = percent;
    return true;
}

Status status() {
    portENTER_CRITICAL(&statusMux);
    const Status copy = shared;
    portEXIT_CRITICAL(&statusMux);
    return copy;
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "finddepth", 9) != 0 || (command[9] != '\0' && command[9] != ' ')) return false;
    const char *rest = command + 9;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned n = 0;
    if (sscanf(rest, "stream %u", &n) == 1) {
        streamIntervalMs = n == 0 ? 0 : 1000 / (n > 50 ? 50 : n);
        Serial.printf("FINDDEPTH_STREAM %u\n", n > 50 ? 50 : n);
        return true;
    }
#if defined(VERSIONDEV)
    float value = NAN;
    if (strcmp(rest, "enter") == 0) {
        const bool pressed = stateMachine != nullptr && stateMachine->is("menu.idle"_s) &&
                             pressMenuEntryForRemote(Menu::FindDepth);
        Serial.printf("RAD_FINDDEPTH_ENTER %s\n", pressed ? "ok" : "refused");
        return true;
    }
    if (strcmp(rest, "go") == 0) {
        press();
        Serial.println("RAD_FINDDEPTH_GO");
        return true;
    }
    if (strcmp(rest, "clear") == 0) {
        forget();
        announce();
        return true;
    }
    if (strcmp(rest, "leave") == 0) {
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        Serial.println("RAD_FINDDEPTH_LEAVE");
        return true;
    }
    if (sscanf(rest, "margin %f", &value) == 1) {
        marginNow = clampMargin(value, configNow());
        announce();
        return true;
    }
    if (sscanf(rest, "repeat %u", &n) == 1) {
        repeatAsked = static_cast<uint8_t>(n > maxRepeat ? maxRepeat : n);
        Serial.printf("RAD_FINDDEPTH_REPEAT %u\n", static_cast<unsigned>(repeatAsked.load()));
        return true;
    }
    char name[20] = {};
    if (sscanf(rest, "set %19s %f", name, &value) == 2 && setConfig(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_FINDDEPTH_ERROR unknown");
    return true;
}

bool consoleBusy() { return streamIntervalMs != 0; }

void consolePoll() {
    if (streamIntervalMs == 0) return;
    const uint32_t now = millis();
    if (now - streamedAtMs < streamIntervalMs) return;
    streamedAtMs = now;
    const Status s = status();
    if (!s.running) return;
    // FINDDEPTH,<ms>,<phase>,<commanded>,<measured>,<lag>,<force>,<held>,<cap>
    Serial.printf("FINDDEPTH,%u,%s,%.2f,%.2f,%.2f,%d,%d,%.1f\n", static_cast<unsigned>(now), phaseName(s.phase),
                  orMinus(s.commandedMm), orMinus(s.liveMeasuredMm), s.liveLagMm, s.forcePercent, s.held ? 1 : 0,
                  orMinus(s.capPercent));
}

}  // namespace find_depth
