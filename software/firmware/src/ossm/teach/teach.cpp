#include "teach.h"

#include <Arduino.h>
#include <esp_log.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <new>

#include "constants/Config.h"
#include "components/HeaderBar.h"
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/pages/health.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "ossm/streaming/saved_pattern.h"
#include "services/display.h"
#include "services/displayStats.h"
#include "services/driveGuard.h"
#include "services/driveTuning.h"
#include "services/encoder.h"
#include "services/forceLimit.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/ossmHat.h"
#include "services/screenPacer.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "stiffness_logic.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace teach {
namespace {

constexpr const char *tag = "Teach";

// The constants in use: the defaults, changed over USB serial on
// development builds (`teach set`). The task copies them each pass.
portMUX_TYPE configMux = portMUX_INITIALIZER_UNLOCKED;
Config sharedConfig;

Config configNow() {
    portENTER_CRITICAL(&configMux);
    const Config copy = sharedConfig;
    portEXIT_CRITICAL(&configMux);
    return copy;
}

std::atomic<uint32_t> pressCount{0};
std::atomic<uint32_t> againCount{0};
std::atomic<bool> leaveAsked{false};
std::atomic<bool> leaveUnhomes{false};
std::atomic<bool> taskRunning{false};
// The method picked before recording (encoder or `teach method`).
std::atomic<uint8_t> methodWanted{static_cast<uint8_t>(Method::Free)};
// Development builds: a synthetic recording instead of a hand (`teach synth`).
struct Synth {
    float lo, hi, hz, seconds;
};
portMUX_TYPE synthMux = portMUX_INITIALIZER_UNLOCKED;
Synth synthWanted{};
std::atomic<bool> synthAsked{false};

portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
Status shared;

// The last pattern (`teach pattern`) and the window Streaming takes once.
portMUX_TYPE patternMux = portMUX_INITIALIZER_UNLOCKED;
Pattern lastPattern;
bool windowPending = false;
int windowSlot = -1;
float windowDepth = 0;
float windowStroke = 0;

void publish(const Status &status) {
    portENTER_CRITICAL(&statusMux);
    shared = status;
    portEXIT_CRITICAL(&statusMux);
}

struct Start {
    uint32_t screen;
    uint64_t revision;
};

// The register mask of a teach session: the three gains, and 0x01 for Free.
uint8_t sessionMask(bool outputOff) {
    uint8_t mask = stiffness::sessionMask();
    if (outputOff) mask = static_cast<uint8_t>(mask | driveTuning::outputEnableBit);
    return mask;
}

uint16_t capKnownNow() {
#if OSSM_HAT_SERIAL_BACKEND
    return getOssmHatOutputCap().known;
#else
    return 0;
#endif
}

bool inMode(uint64_t revision) {
    return motorSafetyEventCurrent(revision) && (stateMachine->is("teach"_s) || stateMachine->is("teach.idle"_s));
}

// Millimetres out from home, positive outwards (the native frame counts
// outwards negative), as in the constant-pressure hold.
int32_t toSteps(float depthMm) {
    return -static_cast<int32_t>(std::lround(depthMm * ::Config::Driver::stepsPerMM));
}
float commandedDepth() { return -static_cast<float>(stepper->getCurrentPosition()) / ::Config::Driver::stepsPerMM; }
bool measuredDepth(float &depthMm, uint32_t &sequence, uint32_t &atMs) {
    MotorPositionSample sample;
    if (!readMotorPositionSample(sample)) return false;
    depthMm = -sample.positionMm;
    sequence = sample.sequence;
    atMs = sample.sampledAtMs;
    return true;
}
uint32_t telemetryContinuity() {
    OssmHatTelemetry telemetry;
    return readOssmHatTelemetry(telemetry) ? telemetry.continuity : 0;
}

class Mode {
  public:
    Mode(uint32_t screen, uint64_t revision) : screen_(screen), revision_(revision) {}
    ~Mode() { delete[] log_; }
    void run();

  private:
    uint32_t screen_;
    uint64_t revision_;
    Config config_;
    Status status_;
    Phase phase_ = Phase::Ready;
    float strokeMm_ = 0;
    // Recording.
    int16_t *log_ = nullptr;
    size_t logCapacity_ = 0;
    Recorder recorder_;
    bool sessionOpen_ = false;
    float lastTargetMm_ = NAN;
    uint32_t lastSequence_ = 0;
    uint32_t lastReadingAtMs_ = 0;
    uint32_t recordStartMs_ = 0;
    uint32_t nextTickMs_ = 0;
    uint32_t farSinceMs_ = 0;
    uint32_t startContinuity_ = 0;
    Pattern pattern_;
    // Controls.
    uint32_t seenPresses_ = pressCount.load();
    uint32_t seenAgains_ = againCount.load();
    long lastEncoder_ = 0;
    // Page.
    uint32_t drawnAtMs_ = 0;
    char lastPage_[6][24] = {};

    bool here() const { return inMode(revision_); }
    bool prepare();
    void command(float depthMm);
    void stop() { stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent); }
    bool arm();
    void beginRecording();
    void stepRecording(uint32_t now);
    void finishRecording(StopCause cause);
    void restoreDrive();
    void review();
    void synthesize(const Synth &synth);
    bool saveAndOpen(bool unhome);
    void handleMethodEncoder();
    void draw(bool force);
    void page(const char *title, const char *a, const char *b, const char *c);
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
    strokeMm_ = calibration.measuredStrokeSteps / ::Config::Driver::stepsPerMM;
    if (strokeMm_ < 0) strokeMm_ = -strokeMm_;
#if OSSM_HAT_SERIAL_BACKEND
    const bool busOwned = getOssmHatBusMode() == OssmHatBusMode::StepDir;
#else
    const bool busOwned = false;
#endif
    float depth = 0;
    uint32_t sequence = 0, at = 0;
    const bool measured = measuredDepth(depth, sequence, at);
    if (!busOwned || !measured || !forceLimit::armPressureCap()) {
        phase_ = Phase::Unavailable;
        status_.phase = phase_;
        publish(status_);
        page("Teach by hand", "Needs an OSSM HAT as", "the bus's only master", "and STEP/DIR control.");
        Serial.printf("TEACH,unavailable,bus=%d,measured=%d\n", busOwned ? 1 : 0, measured ? 1 : 0);
        return false;
    }
    Serial.printf("TEACH,session,stroke=%.1f,own18=%u,at=%.2f\n", strokeMm_, static_cast<unsigned>(capKnownNow()),
                  depth);
    return true;
}

void Mode::command(float depthMm) {
    lastTargetMm_ = depthMm;
    stepper->setSpeedInHz(static_cast<uint32_t>(config_.followMmS * ::Config::Driver::stepsPerMM));
    stepper->setAcceleration(static_cast<int32_t>(config_.followMmS2 * ::Config::Driver::stepsPerMM));
    stepper->moveToForOwner(toSteps(depthMm), revision_, motorSafetyEventCurrent, false);
}

// The cap to its least, confirmed; then the softest gains (both methods)
// and, for Free, 0x01 = 0 and the motor disabled on its enable line. False
// when the cap could not be confirmed: nothing is freed then.
bool Mode::arm() {
    phase_ = Phase::Arming;
    status_.phase = phase_;
    status_.outputOff = status_.outputOffRefused = status_.gainsSoft = status_.enableOff = false;
    publish(status_);
    draw(true);
    forceLimit::setPressureCapPercent(config_.slackCapPercent);
    const uint32_t start = millis();
    while (!forceLimit::pressureCapInForce()) {
        if (!here() || millis() - start > 1500) {
            Serial.printf("TEACH,arm,refused,cap not confirmed,cap18=%u\n", static_cast<unsigned>(capKnownNow()));
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    const Method method = static_cast<Method>(methodWanted.load());
    status_.method = method;
    const bool free = method == Method::Free;
    sessionOpen_ = driveTuning::beginSession(2500, driveTuning::Owner::Teach, sessionMask(free));
    if (!sessionOpen_) Serial.println("TEACH,arm,noSession,cap only");
    if (free && sessionOpen_) {
        uint16_t applied = 0;
        const auto result = driveTuning::set(drive_tuning::outputEnableRegister, 0, &applied, 600);
        status_.outputOff = result == driveTuning::Result::Applied;
        status_.outputOffRefused = !status_.outputOff;
        Serial.printf("TEACH,outputOff,%s,0x01=%u\n", driveTuning::resultName(result),
                      static_cast<unsigned>(driveTuning::current(drive_tuning::outputEnableRegister)));
    }
    if (sessionOpen_) {
        // The Stiffness table's softest row, softest-first order: Guided's
        // feel, and in Free what the shaft meets if the drive ignores the
        // enable line and 0x01, and how softly it takes hold again after.
        stiffness::Gains own;
        own.position = driveTuning::original(drive_tuning::positionGainRegister);
        own.speed = driveTuning::original(drive_tuning::speedGainRegister);
        own.integral = driveTuning::original(drive_tuning::speedIntegralRegister);
        const stiffness::Gains soft = stiffness::gainsFor(stiffness::minimumPercent, own);
        uint16_t order[3];
        const size_t count = stiffness::writeOrder(own, soft, order);
        bool all = soft.known();
        for (size_t i = 0; i < count && here(); ++i) {
            const auto result = driveTuning::set(order[i], stiffness::valueOf(soft, order[i]));
            all = all && result == driveTuning::Result::Applied;
        }
        status_.gainsSoft = all;
        Serial.printf("TEACH,gains,%s,07=%u,05=%u,06=%u\n", all ? "soft" : "partial", soft.position, soft.speed,
                      soft.integral);
    }
    if (free && here()) {
        // Free: the motor disabled on its enable line (ENA HIGH), the STEP/DIR
        // stop. Pulses stop first; the follower goes on moving the STEP target
        // with the carriage so the drive's target is where the rod is if the
        // drive counts pulses while disabled.
        stop();
        const uint32_t start = millis();
        while (stepper->isRunning() && millis() - start < 200) vTaskDelay(pdMS_TO_TICKS(2));
        stepper->disableOutputs();
        status_.enableOff = true;
        Serial.println("TEACH,enable,off");
    }
    return here();
}

void Mode::beginRecording() {
    if (!log_) {
        logCapacity_ = config_.tickMs ? config_.maxRecordMs / config_.tickMs : 0;
        log_ = new (std::nothrow) int16_t[logCapacity_];
        if (!log_) {
            Serial.println("TEACH,record,refused,no memory");
            logCapacity_ = 0;
            return;
        }
    }
    if (!arm()) {
        restoreDrive();
        phase_ = Phase::Ready;
        return;
    }
    recorder_.start(log_, logCapacity_, strokeMm_, config_);
    status_.stopCause = StopCause::None;
    status_.follows = 0;
    status_.savedSlot = -1;
    status_.saveFailed = false;
    lastTargetMm_ = commandedDepth();
    farSinceMs_ = 0;
    startContinuity_ = telemetryContinuity();
    recordStartMs_ = nextTickMs_ = millis();
    phase_ = Phase::Recording;
    Serial.printf("TEACH,recording,method=%s,enableOff=%d,outputOff=%d,gainsSoft=%d,cap18=%u\n",
                  methodName(status_.method), status_.enableOff ? 1 : 0, status_.outputOff ? 1 : 0, status_.gainsSoft ? 1 : 0, static_cast<unsigned>(capKnownNow()));
}

void Mode::stepRecording(uint32_t now) {
    float measured = NAN;
    uint32_t sequence = 0, at = 0;
    const bool fresh = measuredDepth(measured, sequence, at);
    if (fresh && sequence != lastSequence_) {
        lastSequence_ = sequence;
        lastReadingAtMs_ = now;
        // The follower: the target to the carriage, inside the stroke.
        const float target = followTarget(measured, strokeMm_, config_);
        if (followDue(target, lastTargetMm_, config_)) {
            command(target);
            ++status_.follows;
        }
    }
    if (readingsStale(fresh && lastReadingAtMs_ != 0, lastReadingAtMs_, now, config_)) {
        finishRecording(StopCause::Telemetry);
        return;
    }
    const float lag = fresh ? commandedDepth() - measured : 0;
    status_.lagMm = lag;
    // The carriage is pushed past an end of the stroke: the target stays at
    // the keepout, so that lag is the hand's, not the follower's.
    const bool pastEnd = fresh && (measured < config_.keepoutMm || measured > strokeMm_ - config_.keepoutMm);
    if (!pastEnd && lagTooLarge(lag, now, farSinceMs_, config_)) {
        finishRecording(StopCause::Lag);
        return;
    }
    while (static_cast<int32_t>(now - nextTickMs_) >= 0 && fresh) {
        nextTickMs_ += config_.tickMs;
        if (!recorder_.add(measured)) {
            finishRecording(StopCause::Full);
            return;
        }
    }
    status_.recordedMs = now - recordStartMs_;
    status_.samples = static_cast<uint32_t>(recorder_.count());
    status_.outOfRange = recorder_.outOfRange();
    status_.measuredMm = measured;
}

// Every register this mode changed goes back (gains, then 0x01, by the
// layer's order); the cap stays at its least until the next play mode or
// homing hands it back (forceLimit::restart, releaseDriveCap).
void Mode::restoreDrive() {
    forceLimit::setPressureCapPercent(config_.slackCapPercent);
    if (status_.enableOff) {
        // Never left disabled by a path that skipped finishRecording.
        if (here()) enableMotorOutputs();
        status_.enableOff = false;
        status_.needsRehome = true;
    }
    if (!sessionOpen_) return;
    if (!driveTuning::endSession(2500, driveTuning::Owner::Teach))
        Serial.println("TEACH,restore,unconfirmed");
    sessionOpen_ = false;
    status_.gainsSoft = false;
    status_.outputOff = false;
}

void Mode::finishRecording(StopCause cause) {
    phase_ = Phase::Finishing;
    status_.phase = phase_;
    status_.stopCause = cause;
    publish(status_);
    // The target onto the carriage, and stop following.
    float measured = NAN;
    uint32_t sequence = 0, at = 0;
    if (here() && measuredDepth(measured, sequence, at)) {
        command(followTarget(measured, strokeMm_, config_));
        const uint32_t start = millis();
        while (stepper->isRunning() && here() && millis() - start < 500) vTaskDelay(pdMS_TO_TICKS(5));
    }
    stop();
    // The drive's own following error before its output comes back (bench
    // log: with the output off, does the drive's target follow the pulses?).
    status_.followingErrorKnown = false;
    if (status_.outputOff) {
        const uint32_t asked = millis();
#if OSSM_HAT_SERIAL_BACKEND
        requestOssmHatDriveConfigRead();
#endif
        int32_t counts = 0;
        uint32_t readAt = 0;
        while (millis() - asked < 400) {
            if (driveTuning::followingErrorCounts(counts, readAt) && static_cast<int32_t>(readAt - asked) >= 0) {
                status_.followingErrorKnown = true;
                status_.followingErrorCounts = counts;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    // Free: the enable line back on while the cap is still at its least and
    // the gains still soft, so whatever target the drive held takes hold
    // gently; then where the carriage went is logged before the gains return.
    bool enableRestored = true;
    float beforeEnable = NAN;
    if (status_.enableOff) {
        measuredDepth(beforeEnable, sequence, at);
        enableRestored = here() && enableMotorOutputs();
        status_.enableOff = false;
        vTaskDelay(pdMS_TO_TICKS(300));
        float afterEnable = NAN;
        measuredDepth(afterEnable, sequence, at);
        Serial.printf("TEACH,enable,%s,before=%.2f,after=%.2f\n", enableRestored ? "on" : "refused", beforeEnable,
                      afterEnable);
    }
    restoreDrive();
    // Settle, then compare the target with the carriage.
    vTaskDelay(pdMS_TO_TICKS(150));
    float settled = NAN;
    const bool read = measuredDepth(settled, sequence, at);
    status_.measuredMm = read ? settled : NAN;
    status_.commandedMm = commandedDepth();
    status_.shallowestSeenMm = recorder_.shallowestSeenMm();
    status_.deepestSeenMm = recorder_.deepestSeenMm();
    const bool continuityChanged = startContinuity_ == 0 || telemetryContinuity() != startContinuity_;
    // A recording with the motor disabled always homes again before the next
    // play: the drive's own target was not held while it was off.
    status_.needsRehome = status_.method == Method::Free || !enableRestored ||
        needsRehome(status_.commandedMm, status_.measuredMm, continuityChanged, status_.shallowestSeenMm, config_);
    Serial.printf("TEACH,stopped,cause=%s,ms=%u,ticks=%u,outOfRange=%u,follows=%u,commanded=%.2f,measured=%.2f,"
                  "fe=%ld,feKnown=%d,continuity=%d,rehome=%d,seen=%.2f..%.2f\n",
                  stopCauseName(cause), static_cast<unsigned>(status_.recordedMs),
                  static_cast<unsigned>(recorder_.count()), static_cast<unsigned>(recorder_.outOfRange()),
                  static_cast<unsigned>(status_.follows), status_.commandedMm, status_.measuredMm,
                  static_cast<long>(status_.followingErrorCounts), status_.followingErrorKnown ? 1 : 0,
                  continuityChanged ? 1 : 0, status_.needsRehome ? 1 : 0,
                  std::isfinite(status_.shallowestSeenMm) ? status_.shallowestSeenMm : -1.0f,
                  std::isfinite(status_.deepestSeenMm) ? status_.deepestSeenMm : -1.0f);
    review();
}

void Mode::review() {
    status_.outcome = toPattern(recorder_.data(), recorder_.count(), strokeMm_, pattern_, config_);
    status_.periodMs = pattern_.periodMs;
    status_.loMm = pattern_.loMm;
    status_.hiMm = pattern_.hiMm;
    status_.depthPercent = pattern_.depthPercent;
    status_.strokePercent = pattern_.strokePercent;
    status_.rmsErrorMm = pattern_.rmsErrorMm;
    status_.maxErrorMm = pattern_.maxErrorMm;
    status_.peakMmS = pattern_.peakMmS;
    status_.realTimeSpeedPercent = pattern_.realTimeSpeedPercent;
    portENTER_CRITICAL(&patternMux);
    lastPattern = pattern_;
    portEXIT_CRITICAL(&patternMux);
    phase_ = Phase::Review;
    Serial.printf("TEACH,review,outcome=%s,periodMs=%u,lo=%.2f,hi=%.2f,depth=%.1f,stroke=%.1f,rms=%.2f,max=%.2f,"
                  "peakMmS=%.0f,speedHint=%.0f\n",
                  outcomeName(status_.outcome), static_cast<unsigned>(pattern_.periodMs), pattern_.loMm,
                  pattern_.hiMm, pattern_.depthPercent, pattern_.strokePercent, pattern_.rmsErrorMm,
                  pattern_.maxErrorMm, pattern_.peakMmS, pattern_.realTimeSpeedPercent);
}

// A synthetic recording (development builds): strokes between lo and hi at
// hz for seconds, straight into review. Nothing moves.
void Mode::synthesize(const Synth &synth) {
    if (!log_) {
        logCapacity_ = config_.tickMs ? config_.maxRecordMs / config_.tickMs : 0;
        log_ = new (std::nothrow) int16_t[logCapacity_];
        if (!log_) return;
    }
    recorder_.start(log_, logCapacity_, strokeMm_, config_);
    const size_t n = static_cast<size_t>(synth.seconds * 1000.0f / config_.tickMs);
    for (size_t i = 0; i < n; ++i) {
        const float t = i * config_.tickMs / 1000.0f;
        const float depth = synth.lo + (synth.hi - synth.lo) * 0.5f * (1.0f - std::cos(2.0f * 3.14159265f * synth.hz * t));
        if (!recorder_.add(depth)) break;
    }
    status_.stopCause = StopCause::User;
    status_.recordedMs = static_cast<uint32_t>(recorder_.count() * config_.tickMs);
    status_.samples = static_cast<uint32_t>(recorder_.count());
    status_.outOfRange = recorder_.outOfRange();
    status_.needsRehome = false;
    status_.savedSlot = -1;
    status_.saveFailed = false;
    Serial.printf("TEACH,synth,lo=%.1f,hi=%.1f,hz=%.2f,s=%.1f,ticks=%u\n", synth.lo, synth.hi, synth.hz,
                  synth.seconds, static_cast<unsigned>(recorder_.count()));
    review();
}

// Leave for the menu, save there (a slot is written only in the menu, with
// the motor stopped, as the Dashboard's save is) and open Streaming. True
// once saved.
bool Mode::saveAndOpen(bool unhome) {
    stateMachine->process_event(TeachLeft{revision_, unhome || status_.needsRehome});
    const uint32_t start = millis();
    while (!stateMachine->is("menu.idle"_s)) {
        if (millis() - start > 3000) {
            Serial.println("TEACH,save,refused,menu not reached");
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    const auto catalog = streaming::getPatternCatalog();
    bool occupied[streaming::patternSlotCount] = {};
    const char *names[streaming::patternSlotCount] = {};
    for (size_t i = 0; i < streaming::patternSlotCount; ++i) {
        occupied[i] = catalog.slots[i].periodMs != 0;
        names[i] = catalog.slots[i].name;
    }
    int slot = chooseSlot(occupied, names, streaming::patternSlotCount);
    // Every slot holds a pattern the user named: replace the selected one's
    // neighbour, never the selected one (the user's current favourite).
    if (slot < 0) slot = (catalog.selected + streaming::patternSlotCount - 1) % streaming::patternSlotCount;
    char name[streaming::maxPatternNameBytes + 1] = {};
    const size_t nameLength = slotName(slot, name, sizeof(name));
    streaming::SavedPattern value;
    bool written = false;
    if (streaming::makeSavedPattern(value, pattern_.hex, pattern_.length, pattern_.periodMs,
                                    drawn_pattern::SampleFormat::Q16)) {
        stateMachine->process_event(streaming::SavePattern{value, written, slot, name, nameLength});
    }
    bool selected = false;
    if (written) stateMachine->process_event(streaming::SelectPattern{slot, selected});
    Serial.printf("TEACH,save,%s,slot=%d,name=%s,selected=%d\n", written ? "ok" : "failed", slot, name,
                  selected ? 1 : 0);
    status_.savedSlot = written ? slot : -1;
    status_.saveFailed = !written;
    status_.phase = written ? Phase::Saved : Phase::Review;
    publish(status_);
    if (!written) return false;
    portENTER_CRITICAL(&patternMux);
    windowPending = true;
    windowSlot = slot;
    windowDepth = pattern_.depthPercent;
    windowStroke = pattern_.strokePercent;
    portEXIT_CRITICAL(&patternMux);
    // Streaming, as a remote would press it: its preflight, then a double
    // press plays the taught pattern (homing first if the home was doubted).
    if (selected && stateMachine->is("menu.idle"_s)) pressMenuEntryForRemote(Menu::Streaming);
    return true;
}

void Mode::handleMethodEncoder() {
    const long value = encoder.readEncoder();
    if (value == lastEncoder_) return;
    lastEncoder_ = value;
    methodWanted = static_cast<uint8_t>(value % 2 == 0 ? Method::Free : Method::Guided);
}

void Mode::page(const char *title, const char *a, const char *b, const char *c) {
    if (xSemaphoreTake(displayMutex, 100) != pdTRUE) return;
    if (ownsScreen(screen_)) {
        u8g2_t *u8g2 = display.getU8g2();
        ui::clearPage(u8g2, true, true);
        u8g2_SetMaxClipWindow(u8g2);
        u8g2_SetDrawColor(u8g2, 1);
        u8g2_SetFont(u8g2, u8g2_font_helvB08_tf);
        u8g2_DrawUTF8(u8g2, 0, 10, title);
        u8g2_SetFont(u8g2, u8g2_font_6x10_tf);
        u8g2_DrawStr(u8g2, 0, 30, a);
        u8g2_DrawStr(u8g2, 0, 42, b);
        u8g2_DrawStr(u8g2, 0, 54, c);
        flushDisplay();
    }
    xSemaphoreGive(displayMutex);
}

void Mode::draw(bool force) {
    const uint32_t now = millis();
    if (!force && now - drawnAtMs_ < 100) return;
    char lines[6][24] = {};
    char header[24] = {};
    driveGuard::headerText(header, sizeof(header));
    snprintf(lines[0], sizeof(lines[0]), "%s", header[0] ? header : "Teach by hand");
    const Method method = static_cast<Method>(methodWanted.load());
    switch (phase_) {
        case Phase::Ready:
            snprintf(lines[1], sizeof(lines[1]), ">%s", method == Method::Free ? "Free (motor off)" : "Guided (soft)");
            snprintf(lines[2], sizeof(lines[2]), "Press: record");
            snprintf(lines[3], sizeof(lines[3]), "Turn/2x: free/guided");
            snprintf(lines[4], sizeof(lines[4]), "Long: leave");
            break;
        case Phase::Arming:
            snprintf(lines[1], sizeof(lines[1]), "Freeing the rod...");
            break;
        case Phase::Recording:
            snprintf(lines[1], sizeof(lines[1]), "REC %4.1fs %s", status_.recordedMs / 1000.0f,
                     status_.outputOff ? "free" : "guided");
            snprintf(lines[2], sizeof(lines[2]), "At %5.1f mm", std::isfinite(status_.measuredMm) ? status_.measuredMm : 0);
            snprintf(lines[3], sizeof(lines[3]), "Move the rod by hand");
            snprintf(lines[4], sizeof(lines[4]), "Press: stop");
            if (status_.outOfRange) snprintf(lines[5], sizeof(lines[5]), "Past the stroke!");
            break;
        case Phase::Finishing:
            snprintf(lines[1], sizeof(lines[1]), "Holding the rod...");
            break;
        case Phase::Review:
            if (status_.outcome != Outcome::Ok) {
                snprintf(lines[1], sizeof(lines[1]), "%s",
                         status_.outcome == Outcome::TooShort          ? "Too short (0.5s+)"
                         : status_.outcome == Outcome::TooLittleTravel ? "Moved too little"
                                                                       : "Could not use it");
                snprintf(lines[4], sizeof(lines[4]), "Dbl: record again");
            } else {
                snprintf(lines[1], sizeof(lines[1]), "%.1fs %3.0f-%3.0fmm", status_.periodMs / 1000.0f, status_.loMm,
                         status_.hiMm);
                snprintf(lines[2], sizeof(lines[2]), "Fit %.1fmm%s", status_.maxErrorMm,
                         status_.maxErrorMm > config_.fidelityWarnMm ? " (rough)" : "");
                snprintf(lines[3], sizeof(lines[3]), "Press: save & play");
                snprintf(lines[4], sizeof(lines[4]), "Dbl: record again");
            }
            if (status_.needsRehome) snprintf(lines[5], sizeof(lines[5]), "Will home first");
            else if (status_.saveFailed) snprintf(lines[5], sizeof(lines[5]), "Save failed");
            break;
        case Phase::Saved: snprintf(lines[1], sizeof(lines[1]), "Saved"); break;
        case Phase::Unavailable: snprintf(lines[1], sizeof(lines[1]), "Not available"); break;
    }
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
    encoder.setBoundaries(0, 1000, true);
    encoder.setAcceleration(0);
    encoder.setEncoderValue(methodWanted.load() == static_cast<uint8_t>(Method::Free) ? 500 : 501);
    lastEncoder_ = encoder.readEncoder();
    showHeaderIcons = false;
    if (!prepare()) {
        restoreDrive();
        status_.running = false;
        publish(status_);
        const uint32_t start = millis();
        while (here() && millis() - start < 2500) vTaskDelay(pdMS_TO_TICKS(20));
        if (here()) stateMachine->process_event(TeachLeft{revision_, false});
        return;
    }
    // The target where the carriage is (the follower starts from there).
    lastTargetMm_ = commandedDepth();
    ScreenPacer pacer;
    bool postLeft = true;
    bool saved = false;
    while (here()) {
        displayStats::loop();
        const uint32_t now = millis();
        if (phase_ != Phase::Recording) config_ = configNow();
        if (!motorSafetyCanEnableOutputs()) {
            if (phase_ == Phase::Recording) finishRecording(StopCause::Telemetry);
            break;
        }
        if (leaveAsked.load()) {
            if (phase_ == Phase::Recording) finishRecording(StopCause::Leave);
            break;
        }
        // The drive guard: stop recording, put the drive back, let it end
        // the mode on its page.
        const driveGuard::Stop guardStop = driveGuard::takeStop();
        if (guardStop != driveGuard::Stop::None) {
            if (phase_ == Phase::Recording) finishRecording(StopCause::Guard);
            driveGuard::putBackStop(guardStop);
            if (!pages::endPlayForDriveGuard()) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            postLeft = false;
            break;
        }
        const uint32_t presses = pressCount.load();
        const bool pressed = presses != seenPresses_;
        seenPresses_ = presses;
        const uint32_t agains = againCount.load();
        const bool again = agains != seenAgains_;
        seenAgains_ = agains;
        if (synthAsked.exchange(false) && phase_ != Phase::Recording) {
            portENTER_CRITICAL(&synthMux);
            const Synth synth = synthWanted;
            portEXIT_CRITICAL(&synthMux);
            synthesize(synth);
        }
        switch (phase_) {
            case Phase::Ready:
                handleMethodEncoder();
                // A double press also switches (a remote without a knob).
                if (again) methodWanted = static_cast<uint8_t>(
                    static_cast<Method>(methodWanted.load()) == Method::Free ? Method::Guided : Method::Free);
                if (pressed) beginRecording();
                break;
            case Phase::Recording:
                if (pressed) finishRecording(StopCause::User);
                else stepRecording(now);
                break;
            case Phase::Review:
                if (again) {
                    phase_ = Phase::Ready;
                    status_.outcome = Outcome::Ok;
                } else if (pressed && status_.outcome == Outcome::Ok) {
                    postLeft = false;
                    saved = saveAndOpen(false);
                }
                break;
            default: break;
        }
        if (saved || !postLeft) break;
        status_.phase = phase_;
        status_.capKnown = capKnownNow();
        status_.capInForce = forceLimit::pressureCapInForce();
        if (phase_ != Phase::Recording) {
            float measured = NAN;
            uint32_t sequence = 0, at = 0;
            status_.measuredMm = measuredDepth(measured, sequence, at) ? measured : NAN;
        }
        status_.commandedMm = commandedDepth();
        publish(status_);
        draw(false);
        pacer.wait();
    }
    restoreDrive();
    status_.running = false;
    status_.phase = phase_;
    publish(status_);
    const bool asked = leaveAsked.exchange(false);
    if (postLeft && here())
        stateMachine->process_event(TeachLeft{revision_, (asked && leaveUnhomes.load()) || status_.needsRehome});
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
            forceLimit::setPressureCapPercent(Config{}.slackCapPercent);
        }
    }
    taskRunning = false;
    vTaskDelete(nullptr);
}

// The stream (`teach stream <hz>`).
uint32_t streamIntervalMs = 0;
uint32_t streamedAtMs = 0;

float finiteOr(float value, float fallback) { return std::isfinite(value) ? value : fallback; }

void announce() {
    const Status s = status();
    Serial.printf(
        "RAD_TEACH {\"running\":%s,\"phase\":\"%s\",\"method\":\"%s\",\"enableOff\":%s,\"outputOff\":%s,\"outputOffRefused\":%s,"
        "\"gainsSoft\":%s,\"capKnown\":%u,\"capInForce\":%s,\"stopCause\":\"%s\",\"outcome\":\"%s\","
        "\"recordedMs\":%u,\"ticks\":%u,\"outOfRange\":%u,\"measuredMm\":%.2f,\"commandedMm\":%.2f,\"lagMm\":%.2f,"
        "\"seenMm\":[%.2f,%.2f],\"follows\":%u,\"needsRehome\":%s,\"fe\":%ld,\"feKnown\":%s,\"periodMs\":%u,"
        "\"loMm\":%.2f,\"hiMm\":%.2f,\"depth\":%.1f,\"stroke\":%.1f,\"rmsMm\":%.2f,\"maxMm\":%.2f,\"peakMmS\":%.0f,"
        "\"speedHint\":%.0f,\"savedSlot\":%d,\"saveFailed\":%s}\n",
        s.running ? "true" : "false", phaseName(s.phase), methodName(s.method), s.enableOff ? "true" : "false",
        s.outputOff ? "true" : "false",
        s.outputOffRefused ? "true" : "false", s.gainsSoft ? "true" : "false", static_cast<unsigned>(s.capKnown),
        s.capInForce ? "true" : "false", stopCauseName(s.stopCause), outcomeName(s.outcome),
        static_cast<unsigned>(s.recordedMs), static_cast<unsigned>(s.samples), static_cast<unsigned>(s.outOfRange),
        finiteOr(s.measuredMm, -1), finiteOr(s.commandedMm, -1), s.lagMm, finiteOr(s.shallowestSeenMm, -1),
        finiteOr(s.deepestSeenMm, -1), static_cast<unsigned>(s.follows), s.needsRehome ? "true" : "false",
        static_cast<long>(s.followingErrorCounts), s.followingErrorKnown ? "true" : "false",
        static_cast<unsigned>(s.periodMs), s.loMm, s.hiMm, s.depthPercent, s.strokePercent, s.rmsErrorMm,
        s.maxErrorMm, s.peakMmS, s.realTimeSpeedPercent, s.savedSlot, s.saveFailed ? "true" : "false");
}

#if defined(VERSIONDEV)
bool setConfig(const char *name, float value) {
    portENTER_CRITICAL(&configMux);
    Config &c = sharedConfig;
    bool known = true;
    if (strcmp(name, "followDeadband") == 0) c.followDeadbandMm = clampf(value, 0.05f, 5);
    else if (strcmp(name, "followMmS") == 0) c.followMmS = clampf(value, 20, 1000);
    else if (strcmp(name, "followMmS2") == 0) c.followMmS2 = clampf(value, 200, 20000);
    else if (strcmp(name, "maxLag") == 0) c.maxLagMm = clampf(value, 2, 60);
    else if (strcmp(name, "lagForMs") == 0) c.lagForMs = static_cast<uint32_t>(clampf(value, 20, 5000));
    else if (strcmp(name, "staleMs") == 0) c.staleMs = static_cast<uint32_t>(clampf(value, 5, 5000));
    else if (strcmp(name, "keepout") == 0) c.keepoutMm = clampf(value, 0.5f, 20);
    else if (strcmp(name, "still") == 0) c.stillMm = clampf(value, 0.2f, 10);
    else if (strcmp(name, "rehome") == 0) c.rehomeMm = clampf(value, 0.3f, 20);
    else if (strcmp(name, "maxRecordMs") == 0) c.maxRecordMs = static_cast<uint32_t>(clampf(value, 1000, 60000));
    else known = false;
    portEXIT_CRITICAL(&configMux);
    return known;
}
#endif

}  // namespace

void start() {
    leaveAsked = false;
    leaveUnhomes = false;
    auto *context = new (std::nothrow) Start{claimScreen(), getMotorSafetyStatus().controlRevision};
    if (!context) return;
    if (!Tasks::startOperation(modeTask, "teachTask", 6 * configMINIMAL_STACK_SIZE, nullptr, context,
                               Tasks::operationTaskCore, 2)) {
        delete context;
    }
}

void press() { pressCount.fetch_add(1); }

void again() { againCount.fetch_add(1); }

void leave(bool unhome) {
    // The drive's own values go back at once (emergencyStop's restore does
    // it too); the task stops following and posts TeachLeft.
    driveTuning::restore();
    leaveUnhomes = unhome;
    leaveAsked = true;
}

bool leaving() { return leaveAsked.load(); }

Status status() {
    portENTER_CRITICAL(&statusMux);
    const Status copy = shared;
    portEXIT_CRITICAL(&statusMux);
    return copy;
}

bool takeTaughtWindow(int selectedSlot, float &depthPercent, float &strokePercent) {
    portENTER_CRITICAL(&patternMux);
    const bool use = windowPending && windowSlot == selectedSlot;
    if (use) {
        depthPercent = windowDepth;
        strokePercent = windowStroke;
    }
    windowPending = false;
    portEXIT_CRITICAL(&patternMux);
    return use;
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "teach", 5) != 0 || (command[5] != '\0' && command[5] != ' ')) return false;
    const char *rest = command + 5;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned hz = 0;
    if (sscanf(rest, "stream %u", &hz) == 1) {
        streamIntervalMs = hz == 0 ? 0 : 1000 / (hz > 50 ? 50 : hz);
        Serial.printf("TEACH_STREAM %u\n", hz > 50 ? 50 : hz);
        return true;
    }
    if (strcmp(rest, "pattern") == 0) {
        portENTER_CRITICAL(&patternMux);
        const Pattern p = lastPattern;
        portEXIT_CRITICAL(&patternMux);
        Serial.printf("RAD_TEACH_PATTERN {\"periodMs\":%u,\"samples16\":\"%s\",\"loMm\":%.2f,\"hiMm\":%.2f}\n",
                      static_cast<unsigned>(p.periodMs), p.hex, p.loMm, p.hiMm);
        return true;
    }
#if defined(VERSIONDEV)
    if (strcmp(rest, "enter") == 0) {
        const bool pressed =
            stateMachine != nullptr && stateMachine->is("menu.idle"_s) && pressMenuEntryForRemote(Menu::Teach);
        Serial.printf("RAD_TEACH_ENTER %s\n", pressed ? "ok" : "refused");
        return true;
    }
    if (strcmp(rest, "method free") == 0 || strcmp(rest, "method guided") == 0) {
        methodWanted = static_cast<uint8_t>(rest[7] == 'f' ? Method::Free : Method::Guided);
        announce();
        return true;
    }
    if (strcmp(rest, "record") == 0 || strcmp(rest, "stop") == 0 || strcmp(rest, "save") == 0) {
        press();
        Serial.printf("RAD_TEACH_PRESS %s\n", rest);
        return true;
    }
    if (strcmp(rest, "again") == 0) {
        again();
        Serial.println("RAD_TEACH_AGAIN");
        return true;
    }
    if (strcmp(rest, "leave") == 0) {
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        Serial.println("RAD_TEACH_LEAVE");
        return true;
    }
    if (strcmp(rest, "play") == 0) {
        // In the menu: open Streaming. In Streaming: play or stop the
        // selected saved pattern, as a double press does.
        bool done = false;
        if (stateMachine != nullptr && stateMachine->is("menu.idle"_s)) done = pressMenuEntryForRemote(Menu::Streaming);
        else if (stateMachine != nullptr && stateMachine->is("streaming.idle"_s)) {
            stateMachine->process_event(DoublePress{});
            done = true;
        }
        Serial.printf("RAD_TEACH_PLAY %s\n", done ? "ok" : "refused");
        return true;
    }
    Synth synth{};
    if (sscanf(rest, "synth %f %f %f %f", &synth.lo, &synth.hi, &synth.hz, &synth.seconds) == 4) {
        portENTER_CRITICAL(&synthMux);
        synthWanted = synth;
        portEXIT_CRITICAL(&synthMux);
        synthAsked = true;
        Serial.println("RAD_TEACH_SYNTH");
        return true;
    }
    char name[20] = {};
    float value = NAN;
    if (sscanf(rest, "set %19s %f", name, &value) == 2 && setConfig(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_TEACH_ERROR unknown");
    return true;
}

void consolePoll() {
    if (streamIntervalMs == 0) return;
    const uint32_t now = millis();
    if (now - streamedAtMs < streamIntervalMs) return;
    streamedAtMs = now;
    const Status s = status();
    if (!s.running) return;
    Serial.printf("TEACH,%u,%s,%u,%.2f,%.2f,%.2f,%u,%u,%u,%d,%d\n", static_cast<unsigned>(now), phaseName(s.phase),
                  static_cast<unsigned>(s.recordedMs), finiteOr(s.measuredMm, -1), finiteOr(s.commandedMm, -1),
                  s.lagMm, static_cast<unsigned>(s.capKnown), static_cast<unsigned>(s.samples),
                  static_cast<unsigned>(s.follows), s.outputOff ? 1 : 0, s.gainsSoft ? 1 : 0);
}

}  // namespace teach
