#include "pressure_hold.h"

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
#include "guard_logic.h"
#include "knob_filter.h"
#include "ossm/Events.h"
#include "ossm/pages/health.h"
#include "ossm/state/ble.h"
#include "ossm/state/calibration.h"
#include "ossm/state/menu.h"
#include "ossm/state/session.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "services/board.h"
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

namespace pressure_hold {
namespace {

constexpr const char *tag = "PressureHold";

// The constants in use: the defaults, changed over USB serial on
// development builds (`pressure set`). The task copies them each pass.
portMUX_TYPE configMux = portMUX_INITIALIZER_UNLOCKED;
Config sharedConfig;
std::atomic<uint8_t> keeperNow{static_cast<uint8_t>(StallKeeper::Rewrite)};

Config configNow() {
    portENTER_CRITICAL(&configMux);
    const Config copy = sharedConfig;
    portEXIT_CRITICAL(&configMux);
    return copy;
}

std::atomic<uint32_t> releaseCount{0};
std::atomic<bool> leaveAsked{false};
std::atomic<bool> leaveUnhomes{false};
std::atomic<bool> taskRunning{false};
// Development builds: the knob replaced for a scripted test (NAN = the knob).
std::atomic<float> knobOverride{NAN};

portMUX_TYPE statusMux = portMUX_INITIALIZER_UNLOCKED;
Status shared;

void publish(const Status &status) {
    portENTER_CRITICAL(&statusMux);
    shared = status;
    portEXIT_CRITICAL(&statusMux);
}

struct Start {
    uint32_t screen;
    uint64_t revision;
};

// The cap that leaves the servo no push: register 0x18's least
// (drive_cap::minimumRegister, 5 %), under the 6.3 % at which a held
// carriage starts to press at all (drive_cap::Model).
constexpr float slackCapPercent = 1.0f;

// What the drive's output cap register holds now; 0 unknown (or no serial
// HAT backend: the ALT board).
uint16_t capKnownNow() {
#if OSSM_HAT_SERIAL_BACKEND
    return getOssmHatOutputCap().known;
#else
    return 0;
#endif
}

bool inMode(uint64_t revision) {
    return motorSafetyEventCurrent(revision) &&
           (stateMachine->is("pressureHold"_s) || stateMachine->is("pressureHold.idle"_s));
}

// Millimetres out from home, positive outwards (the native frame counts
// outwards negative), as in the Drive Tuning Lab.
int32_t toSteps(float depthMm) {
    return -static_cast<int32_t>(std::lround(depthMm * ::Config::Driver::stepsPerMM));
}
float commandedDepth() { return -static_cast<float>(stepper->getCurrentPosition()) / ::Config::Driver::stepsPerMM; }
bool measuredDepth(float &depthMm, uint32_t &sequence) {
    MotorPositionSample sample;
    if (!readMotorPositionSample(sample)) return false;
    depthMm = -sample.positionMm;
    sequence = sample.sequence;
    return true;
}

class Mode {
  public:
    Mode(uint32_t screen, uint64_t revision) : screen_(screen), revision_(revision) {}
    void run();

  private:
    uint32_t screen_;
    uint64_t revision_;
    Config config_;
    StallKeeper keeper_ = StallKeeper::Rewrite;
    Status status_;
    float strokeMm_ = 0;
    // Knob.
    knob_filter::TurnDetector knobTurn_;
    float requested_ = 0;
    // Phase.
    Phase phase_ = Phase::Waiting;
    bool needsKnobZero_ = false;  // after no contact or lost readings
    bool released_ = false;
    uint32_t seenReleases_ = releaseCount.load();
    ContactDetector contact_;
    SteadyKnob steadyKnob_;
    uint32_t freeSinceMs_ = 0;  // the hold has looked free since (0 = not)
    uint8_t resumes_ = 0;       // false contacts this approach
    float contactMm_ = NAN;
    float holdMm_ = NAN;
    float lastTargetMm_ = NAN;
    uint32_t holdStartMs_ = 0;
    uint32_t lastRewriteMs_ = 0;
    bool reliefShown_ = false;
    CapPacer pacer_;
    uint32_t streamSequence_ = 0;
    // Page.
    uint32_t lastClick_ = encoderClick.snapshot();
    int shownControl_ = -1;
    float shownValue_ = -1;
    uint32_t drawnAtMs_ = 0;
    char lastPage_[6][24] = {};

    bool here() const { return inMode(revision_); }
    bool prepare();
    void finish();
    float readKnob();
    bool command(float depthMm, float speedMmS, float accelMmS2);
    void stop() { stepper->stopMoveForOwner(revision_, motorSafetyEventCurrent); }
    void setCap(float referencePercent);
    bool waitCap(uint32_t timeoutMs);
    void retract(Retract reason, Phase then);
    void startApproach();
    void approachFromHere();
    void stepApproach(uint32_t now);
    void stepHold(uint32_t now);
    void handleControls();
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
    uint32_t sequence = 0;
    if (!busOwned || !measuredDepth(depth, sequence) || !forceLimit::armPressureCap()) {
        phase_ = Phase::Unavailable;
        status_.phase = phase_;
        publish(status_);
        page("Pressure hold", "Needs an OSSM HAT as", "the bus's only master", "and STEP/DIR control.");
        Serial.printf("PRESSURE,unavailable,bus=%d,measured=%d\n", busOwned ? 1 : 0,
                      measuredDepth(depth, sequence) ? 1 : 0);
        return false;
    }
    // The cap is low from the start: nothing in this mode presses at the
    // servo's own output.
    setCap(config_.approachCapPercent);
    Serial.printf("PRESSURE,session,stroke=%.1f,own18=%u,keeper=%s\n", strokeMm_,
                  static_cast<unsigned>(capKnownNow()), stallKeeperName(keeper_));
    return true;
}

void Mode::finish() {
    // Every way out: no push. A carriage left pressing keeps pressing at the
    // cap in force, enable pin or not, so the cap goes to the least first;
    // the Force Limit raises it once the carriage is free, or homing puts
    // the servo's own back (forceLimit::releaseDriveCap).
    forceLimit::endPressureCap(slackCapPercent);
    status_.running = false;
    status_.phase = phase_;
    publish(status_);
}

float Mode::readKnob() {
#ifdef AJ_DEVELOPMENT_HARDWARE
    const float knob = 0;
#else
    const float knob = pollSpeedKnobPercent();
#endif
    // As the play screen does (play_controls.cpp): turning the knob down
    // takes the speed back from Bluetooth, and a controller that left gives
    // it back once the knob reads zero.
    if (guard_logic::knobTakesOver(knobTurn_.turned(knob, millis()), knob, requested_, settings.speedBLE.has_value(),
                                   settings.speedBLE.value_or(0))) {
        ::resetLastSpeedCommandWasFromBLE();
    }
    if (guard_logic::knobTakesSpeedBack(::hasActiveBLE(), settings.speedBLE.has_value(), settings.speedBLE.value_or(0),
                                        knob, ::Config::Advanced::commandDeadZonePercentage)) {
        settings.speedBLE = std::nullopt;
        ::resetLastSpeedCommandWasFromBLE();
    }
    float value = knob;
    if (settings.speedBLE.has_value()) {
        if (USE_SPEED_KNOB_AS_LIMIT) value = knob * settings.speedBLE.value() / 100;
        else if (::wasLastSpeedCommandFromBLE()) value = settings.speedBLE.value();
    }
    requested_ = value;
    settings.speedKnob = knob;
    if (settings.speed != value) settings.speed = value;
    const float override = knobOverride.load();
    return std::isfinite(override) ? override : value;
}

bool Mode::command(float depthMm, float speedMmS, float accelMmS2) {
    depthMm = clampDepth(depthMm, strokeMm_, config_);
    lastTargetMm_ = depthMm;
    stepper->setSpeedInHz(static_cast<uint32_t>(speedMmS * ::Config::Driver::stepsPerMM));
    stepper->setAcceleration(static_cast<int32_t>(accelMmS2 * ::Config::Driver::stepsPerMM));
    const int8_t result = stepper->moveToForOwner(toSteps(depthMm), revision_, motorSafetyEventCurrent, false);
    if (result != 0) Serial.printf("PRESSURE,move,refused=%d,to=%.2f\n", result, depthMm);
    return result == 0;
}

void Mode::setCap(float referencePercent) {
    status_.capPercent = referencePercent;
    forceLimit::setPressureCapPercent(referencePercent);
}

bool Mode::waitCap(uint32_t timeoutMs) {
    const uint32_t start = millis();
    while (!forceLimit::pressureCapInForce()) {
        if (!here() || millis() - start > timeoutMs) return false;
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return true;
}

// Back off to the contact point less the margin (or to the inner keepout
// when there is no contact point), the cap low first. Bounded: a carriage
// that cannot get there in time is left where it is, with the cap low.
void Mode::retract(Retract reason, Phase then) {
    setCap(config_.approachCapPercent);
    pacer_.reset();
    status_.lastRetract = reason;
    phase_ = Phase::Retracting;
    status_.phase = phase_;
    publish(status_);
    const float to = std::isfinite(contactMm_) ? retractTargetMm(contactMm_, strokeMm_, config_)
                                               : clampDepth(0, strokeMm_, config_);
    Serial.printf("PRESSURE,retract,reason=%s,from=%.2f,to=%.2f\n", retractName(reason), commandedDepth(), to);
    if (motorSafetyEventCurrent(revision_)) {
        stop();
        command(to, config_.retractMmS, config_.retractMmS2);
        const uint32_t start = millis();
        const float distance = std::fabs(commandedDepth() - to) + 20.0f;
        const uint32_t limit = static_cast<uint32_t>(1000.0f * distance / config_.retractMmS) + 500;
        while (stepper->isRunning() && motorSafetyEventCurrent(revision_) && millis() - start < limit) {
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }
    holdMm_ = NAN;
    phase_ = then;
    status_.phase = phase_;
    status_.relief = false;
}

void Mode::startApproach() {
    setCap(config_.approachCapPercent);
    pacer_.reset();
    if (!waitCap(1500)) {
        Serial.println("PRESSURE,approach,refused,cap not confirmed");
        phase_ = Phase::Waiting;
        needsKnobZero_ = true;
        return;
    }
    // The knob at zero again by now, let go, or left: nothing starts, and the
    // next pass does what was asked for.
    if (leaveAsked.load() || releaseCount.load() != seenReleases_ ||
        knobAtZero(steadyKnob_.update(readKnob(), config_), config_)) return;
    resumes_ = 0;
    ++status_.approaches;
    approachFromHere();
}

// The approach, from wherever the carriage is (a new one, or one going on
// past a false contact). The cap is the approach cap already.
void Mode::approachFromHere() {
    contactMm_ = NAN;
    holdMm_ = NAN;
    freeSinceMs_ = 0;
    status_.contactCause = ContactCause::None;
    status_.earlyForcePercent = -1;
    status_.halved = false;
    status_.relief = false;
    phase_ = Phase::Approach;
    contact_.start(millis());
    const float end = strokeMm_ - config_.keepoutMm;
    Serial.printf("PRESSURE,approach,from=%.2f,to=%.2f,mmS=%.1f,cap=%.1f\n", commandedDepth(), end,
                  config_.approachMmS, config_.approachCapPercent);
    if (!command(end, config_.approachMmS, config_.approachMmS2)) {
        phase_ = Phase::Waiting;
        needsKnobZero_ = true;
    }
}

void Mode::stepApproach(uint32_t now) {
    const auto limit = forceLimit::status();
    const auto reading = forceLimit::forceReading();
    ContactReading in;
    in.sequence = reading.sequence;
    in.nowMs = now;
    in.lagMm = limit.lagMm;
    in.speedMmS = config_.approachMmS;
    in.lagScale = stiffness::status().lagScale;
    in.held = limit.pressing;
    in.forcePercent = static_cast<float>(reading.percent);
    // The drive's own speed reading: lag counts as contact only once the
    // carriage has stopped (ContactDetector).
    if (reading.available && std::isfinite(reading.speedRpm))
        in.measuredSpeedMmS = reading.speedRpm / 60.0f *
                              static_cast<float>(::Config::Driver::pulleyToothCount * ::Config::Driver::beltPitchMm);
    if (contact_.sample(in, config_)) {
        float measured = NAN;
        uint32_t sequence = 0;
        if (!measuredDepth(measured, sequence)) measured = commandedDepth() - limit.lagMm;
        contactMm_ = measured;
        status_.contactCause = contact_.cause();
        ++status_.contacts;
        stop();
        const float past = pastContactMm(settings.depth, config_);
        holdMm_ = holdTargetMm(contactMm_, past, strokeMm_, config_);
        Serial.printf("PRESSURE,contact,cause=%s,at=%.2f,lag=%.2f,force=%d,speed=%.1f,commanded=%.2f,hold=%.2f\n",
                      contactCauseName(status_.contactCause), contactMm_, limit.lagMm, reading.percent,
                      in.measuredSpeedMmS, commandedDepth(), holdMm_);
        phase_ = Phase::Pressing;
        holdStartMs_ = now;
        lastRewriteMs_ = now;
        command(holdMm_, config_.pressMmS, config_.pressMmS2);
        return;
    }
    if (!stepper->isRunning()) {
        Serial.printf("PRESSURE,noContact,at=%.2f\n", commandedDepth());
        retract(Retract::NoContact, Phase::NoContact);
        needsKnobZero_ = true;
    }
}

void Mode::stepHold(uint32_t now) {
    if (phase_ == Phase::Pressing && !stepper->isRunning()) {
        phase_ = Phase::Holding;
        holdStartMs_ = now;
        lastRewriteMs_ = now;
        Serial.printf("PRESSURE,holding,target=%.2f,contact=%.2f\n", holdMm_, contactMm_);
    }
    // At the target with no lag and no force: the contact was false (or the
    // body gave way). The approach goes on from here.
    if (phase_ == Phase::Holding && !status_.relief) {
        const float lag = forceLimit::status().lagMm;
        const int force = forceLimit::forceReading().percent;
        if (holdLooksFree(lag, static_cast<float>(force), config_)) {
            if (freeSinceMs_ == 0) freeSinceMs_ = now ? now : 1;
            if (now - freeSinceMs_ >= config_.freeHoldMs && resumes_ < config_.maxResumes) {
                ++resumes_;
                Serial.printf("PRESSURE,falseContact,at=%.2f,hold=%.2f,lag=%.2f,force=%d,resume=%u\n", contactMm_,
                              holdMm_, lag, force, static_cast<unsigned>(resumes_));
                setCap(config_.approachCapPercent);
                pacer_.reset();
                approachFromHere();
                return;
            }
        } else {
            freeSinceMs_ = 0;
        }
    }
    // The Past control moved: the hold aims somewhere else.
    const float past = pastContactMm(settings.depth, config_);
    const float wantedHold = holdTargetMm(contactMm_, past, strokeMm_, config_);
    if (std::fabs(wantedHold - holdMm_) >= 0.25f) {
        holdMm_ = wantedHold;
        if (!status_.relief) command(holdMm_, config_.pressMmS, config_.pressMmS2);
    }
    const uint32_t elapsed = now - holdStartMs_;
    // The stall keeper.
    if (phase_ == Phase::Holding) {
        const auto keep = keeperTarget(keeper_, elapsed, contactMm_, holdMm_, strokeMm_, config_);
        if (keep.relief != status_.relief) {
            status_.relief = keep.relief;
            if (keep.relief) ++status_.reliefs;
            command(keep.depthMm, keep.relief ? config_.reliefMmS : config_.pressMmS,
                    keep.relief ? config_.reliefMmS2 : config_.pressMmS2);
        } else if (keeper_ == StallKeeper::Dither && std::fabs(keep.depthMm - lastTargetMm_) >= 0.05f) {
            command(keep.depthMm, config_.reliefMmS, config_.reliefMmS2);
        }
    }
    // The cap: the pressure, modulated.
    const float knob = status_.pressure;
    const float pressureCap = pressureCapPercent(knob, forceLimit::guardPercent(), config_);
    const auto motion = motionFor(settings.sensation, config_);
    const float shape = shapeAt(motion.motion, motion.hz, elapsed, config_);
    const float wanted = modulatedCapPercent(pressureCap, settings.stroke, shape, config_);
    const float paced = pacer_.next(wanted, now, config_);
    if (paced != status_.capPercent) {
        setCap(paced);
        lastRewriteMs_ = now;  // a new value is a write
    }
    if (phase_ == Phase::Holding && rewriteDue(keeper_, now - lastRewriteMs_, config_)) {
        forceLimit::rewritePressureCap();
        lastRewriteMs_ = now;
        ++status_.rewrites;
    }
    // The halving watch (bench log only).
    if (phase_ == Phase::Holding) {
        status_.holdMs = elapsed;
        const int force = forceLimit::forceReading().percent;
        if (status_.earlyForcePercent < 0 && elapsed >= 1000) status_.earlyForcePercent = force;
        if (status_.earlyForcePercent >= 0 && motion.motion == Motion::Steady &&
            looksHalved(static_cast<float>(status_.earlyForcePercent), static_cast<float>(force)) &&
            !status_.halved) {
            status_.halved = true;
            Serial.printf("PRESSURE,halved,early=%d,now=%d,holdMs=%u,cap18=%u\n", status_.earlyForcePercent, force,
                          static_cast<unsigned>(elapsed), static_cast<unsigned>(capKnownNow()));
        }
    }
}

// The encoder sets the selected control; the button (press()) selects the
// next one. Bluetooth writes the same settings.
void Mode::handleControls() {
    const PlayControls control = session.playControl;
    float *value = control == PlayControls::SENSATION ? &settings.sensation
                 : control == PlayControls::STROKE    ? &settings.stroke
                                                      : &settings.depth;
    const uint32_t click = encoderClick.snapshot();
    if (!encoderClick.unchangedAndIdle(click)) return;
    if (click != lastClick_ || static_cast<int>(control) != shownControl_ || *value != shownValue_) {
        // Another control was selected, or a remote changed this one.
        encoder.setEncoderValue(static_cast<long>(*value));
        lastClick_ = click;
        shownControl_ = static_cast<int>(control);
        shownValue_ = *value;
        return;
    }
    const float turned = clampf(static_cast<float>(encoder.readEncoder()), 0, 100);
    if (encoderClick.unchangedAndIdle(click) && here() && turned != *value) {
        *value = turned;
        shownValue_ = turned;
    }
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
    snprintf(lines[0], sizeof(lines[0]), "%s", header[0] ? header : "Pressure hold");
    switch (phase_) {
        case Phase::Waiting:
            snprintf(lines[1], sizeof(lines[1]), "%s", needsKnobZero_ ? "Knob to 0, then up" : "Turn knob to press");
            break;
        // The load: the force reading on the Force Limit's scale (0 = free).
        case Phase::Approach:
            snprintf(lines[1], sizeof(lines[1]), "Approach  load %d%%", status_.forcePercent);
            break;
        case Phase::Pressing:
            snprintf(lines[1], sizeof(lines[1]), "Press %.0fmm load %d%%", contactMm_, status_.forcePercent);
            break;
        case Phase::Holding:
            snprintf(lines[1], sizeof(lines[1]), "%s %.0fmm%s load %d%%",
                     status_.motion.motion == Motion::Steady ? "Hold" : motionName(status_.motion.motion), contactMm_,
                     status_.relief ? "~" : "", status_.forcePercent);
            break;
        case Phase::Retracting: snprintf(lines[1], sizeof(lines[1]), "Retracting"); break;
        case Phase::Released: snprintf(lines[1], sizeof(lines[1]), "Released: dbl press"); break;
        case Phase::NoContact: snprintf(lines[1], sizeof(lines[1]), "No contact found"); break;
        case Phase::Unavailable: snprintf(lines[1], sizeof(lines[1]), "Not available"); break;
    }
    // Knob: the pressure asked for. Cap: the output cap (0x18, % of the
    // reference supply) in force now, approach and modulation included.
    if (std::isfinite(status_.capPercent))
        snprintf(lines[2], sizeof(lines[2]), "Knob%4.0f%%  Cap%5.1f%%", status_.pressure, status_.capPercent);
    else
        snprintf(lines[2], sizeof(lines[2]), "Knob%4.0f%%  Cap  off", status_.pressure);
    const PlayControls selected = session.playControl;
    const auto motion = motionFor(settings.sensation, config_);
    snprintf(lines[3], sizeof(lines[3]), "%cPast   %4.1f mm", selected == PlayControls::DEPTH ? '>' : ' ',
             pastContactMm(settings.depth, config_));
    if (motion.motion == Motion::Steady)
        snprintf(lines[4], sizeof(lines[4]), "%cMotion steady", selected == PlayControls::SENSATION ? '>' : ' ');
    else
        snprintf(lines[4], sizeof(lines[4]), "%cMotion %s %.1fHz", selected == PlayControls::SENSATION ? '>' : ' ',
                 motionName(motion.motion), motion.hz);
    snprintf(lines[5], sizeof(lines[5]), "%cSwing  %3.0f%%", selected == PlayControls::STROKE ? '>' : ' ',
             settings.stroke);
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
    keeper_ = static_cast<StallKeeper>(keeperNow.load());
    status_ = Status{};
    status_.running = true;
    status_.keeper = keeper_;
    knobTurn_.reset(settings.speedKnob, millis());
    requested_ = settings.speed;
    encoder.setBoundaries(0, 100, false);
    encoder.setAcceleration(10);
    showHeaderIcons = false;
    if (!prepare()) {
        finish();
        // Shown for a moment, then back to the menu.
        const uint32_t start = millis();
        while (here() && millis() - start < 2500) vTaskDelay(pdMS_TO_TICKS(20));
        if (here()) stateMachine->process_event(PressureHoldLeft{revision_, false});
        return;
    }
    ScreenPacer pacer;
    // The mode ends by itself (the motion gate closed, a leave asked for):
    // tell the state machine. Not when the drive guard ended play: its own
    // event takes the machine to the error or cool-down page.
    bool postLeft = true;
    while (here()) {
        displayStats::loop();
        const uint32_t now = millis();
        config_ = configNow();
        keeper_ = static_cast<StallKeeper>(keeperNow.load());
        status_.keeper = keeper_;
        if (!motorSafetyCanEnableOutputs()) break;

        const float knob = steadyKnob_.update(readKnob(), config_);
        status_.pressure = knob;
        status_.pastMm = pastContactMm(settings.depth, config_);
        status_.motion = motionFor(settings.sensation, config_);
        status_.swing = settings.stroke;
        const bool pressingNow = phase_ == Phase::Approach || phase_ == Phase::Pressing || phase_ == Phase::Holding;

        // Leaving (a long press, go:menu): retract, then go.
        if (leaveAsked.load()) {
            if (pressingNow) retract(Retract::Stop, Phase::Waiting);
            stop();
            break;
        }
        // The drive guard: retract first, then let it end play.
        const driveGuard::Stop guardStop = driveGuard::takeStop();
        if (guardStop != driveGuard::Stop::None) {
            if (pressingNow) retract(Retract::Guard, Phase::Waiting);
            driveGuard::putBackStop(guardStop);
            if (!pages::endPlayForDriveGuard()) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            postLeft = false;
            break;
        }
        // Lost telemetry: no pressing on readings that stopped.
        const auto reading = forceLimit::forceReading();
        status_.forcePercent = reading.percent;
        if (pressingNow && telemetryLost(reading.available, reading.atMs, now, config_)) {
            Serial.printf("PRESSURE,telemetryLost,available=%d,ageMs=%ld\n", reading.available ? 1 : 0,
                          static_cast<long>(static_cast<int32_t>(now - reading.atMs)));
            retract(Retract::Telemetry, Phase::Waiting);
            needsKnobZero_ = true;
        }
        // Release / approach again from the remote (double press).
        const uint32_t releases = releaseCount.load();
        if (releases != seenReleases_) {
            seenReleases_ = releases;
            if (pressingNow || phase_ == Phase::Waiting) {
                released_ = true;
                if (pressingNow) retract(Retract::Release, Phase::Released);
                else phase_ = Phase::Released;
            } else if (phase_ == Phase::Released) {
                released_ = false;
                phase_ = Phase::Waiting;
            }
        }
        if (knobAtZero(knob, config_)) {
            needsKnobZero_ = false;
            if (phase_ == Phase::Approach || phase_ == Phase::Pressing || phase_ == Phase::Holding)
                retract(Retract::KnobZero, Phase::Waiting);
            if (phase_ == Phase::NoContact) phase_ = Phase::Waiting;
        }

        switch (phase_) {
            case Phase::Waiting:
                if (!knobAtZero(knob, config_) && !needsKnobZero_ && !released_ &&
                    !telemetryLost(reading.available, reading.atMs, now, config_))
                    startApproach();
                break;
            case Phase::Approach: stepApproach(now); break;
            case Phase::Pressing:
            case Phase::Holding: stepHold(now); break;
            default: break;
        }

        // What the cap is, for the page and the log.
        status_.phase = phase_;
        status_.capRegister = forceLimit::pressureCapRegister();
        status_.capKnown = capKnownNow();
        status_.capInForce = forceLimit::pressureCapInForce();
        status_.contactMm = contactMm_;
        status_.targetMm = lastTargetMm_;
        status_.commandedMm = commandedDepth();
        float measured = NAN;
        uint32_t sequence = 0;
        status_.measuredMm = measuredDepth(measured, sequence) ? measured : NAN;
        status_.lagMm = forceLimit::status().lagMm;
        publish(status_);

        handleControls();
        draw(false);
        pacer.wait();
    }
    finish();
    const bool asked = leaveAsked.exchange(false);
    if (postLeft && here()) stateMachine->process_event(PressureHoldLeft{revision_, asked && leaveUnhomes.load()});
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

// The stream (`pressure stream <hz>`).
uint32_t streamIntervalMs = 0;
uint32_t streamedAtMs = 0;

void announce() {
    const Status s = status();
    Serial.printf(
        "RAD_PRESSURE {\"running\":%s,\"phase\":\"%s\",\"lastRetract\":\"%s\",\"contactCause\":\"%s\","
        "\"keeper\":\"%s\",\"pressure\":%.0f,\"pastMm\":%.1f,\"motion\":\"%s\",\"hz\":%.2f,\"swing\":%.0f,"
        "\"capPercent\":%.1f,\"capRegister\":%u,\"capKnown\":%u,\"capInForce\":%s,\"contactMm\":%.2f,"
        "\"targetMm\":%.2f,\"commandedMm\":%.2f,\"measuredMm\":%.2f,\"lagMm\":%.2f,\"force\":%d,"
        "\"earlyForce\":%d,\"halved\":%s,\"relief\":%s,\"holdMs\":%u,\"rewrites\":%u,\"reliefs\":%u,"
        "\"approaches\":%u,\"contacts\":%u}\n",
        s.running ? "true" : "false", phaseName(s.phase), retractName(s.lastRetract), contactCauseName(s.contactCause),
        stallKeeperName(s.keeper), s.pressure, s.pastMm, motionName(s.motion.motion), s.motion.hz, s.swing,
        std::isfinite(s.capPercent) ? s.capPercent : -1.0f, static_cast<unsigned>(s.capRegister),
        static_cast<unsigned>(s.capKnown), s.capInForce ? "true" : "false",
        std::isfinite(s.contactMm) ? s.contactMm : -1.0f, std::isfinite(s.targetMm) ? s.targetMm : -1.0f,
        std::isfinite(s.commandedMm) ? s.commandedMm : -1.0f, std::isfinite(s.measuredMm) ? s.measuredMm : -1.0f,
        s.lagMm, s.forcePercent, s.earlyForcePercent, s.halved ? "true" : "false", s.relief ? "true" : "false",
        static_cast<unsigned>(s.holdMs), static_cast<unsigned>(s.rewrites), static_cast<unsigned>(s.reliefs),
        static_cast<unsigned>(s.approaches), static_cast<unsigned>(s.contacts));
}

#if defined(VERSIONDEV)
bool setConfig(const char *name, float value) {
    portENTER_CRITICAL(&configMux);
    Config &c = sharedConfig;
    bool known = true;
    if (strcmp(name, "approachCap") == 0) c.approachCapPercent = clampf(value, 6, 20);
    else if (strcmp(name, "approachMmS") == 0) c.approachMmS = clampf(value, 2, 40);
    else if (strcmp(name, "contactLag") == 0) c.contactLagMm = clampf(value, 0.3f, 10);
    else if (strcmp(name, "contactForce") == 0) c.contactForcePercent = clampf(value, 5, 100);
    else if (strcmp(name, "contactReadings") == 0) c.contactReadings = static_cast<uint8_t>(clampf(value, 1, 20));
    else if (strcmp(name, "floor") == 0) c.pressFloorPercent = clampf(value, 6, 20);
    else if (strcmp(name, "top") == 0) c.pressTopPercent = clampf(value, c.pressFloorPercent, 40);
    else if (strcmp(name, "maxPast") == 0) c.maxPastContactMm = clampf(value, 0, 30);
    else if (strcmp(name, "backOff") == 0) c.backOffMm = clampf(value, 1, 30);
    else if (strcmp(name, "rewriteMs") == 0) c.rewriteEveryMs = static_cast<uint32_t>(clampf(value, 200, 10000));
    else if (strcmp(name, "reliefEveryMs") == 0) c.reliefEveryMs = static_cast<uint32_t>(clampf(value, 200, 10000));
    else if (strcmp(name, "reliefForMs") == 0) c.reliefForMs = static_cast<uint32_t>(clampf(value, 50, 2000));
    else if (strcmp(name, "reliefMm") == 0) c.reliefMm = clampf(value, 0, 10);
    else if (strcmp(name, "ditherMm") == 0) c.ditherMm = clampf(value, 0, 5);
    else if (strcmp(name, "ditherHz") == 0) c.ditherHz = clampf(value, 0.1f, 5);
    else if (strcmp(name, "staleMs") == 0) c.staleMs = static_cast<uint32_t>(clampf(value, 5, 5000));
    else if (strcmp(name, "capUpdateMs") == 0) c.capUpdateMs = static_cast<uint32_t>(clampf(value, 40, 1000));
    else known = false;
    portEXIT_CRITICAL(&configMux);
    return known;
}
#endif

}  // namespace

void start() {
    leaveAsked = false;
    leaveUnhomes = false;
    // Approach from a fresh state: Past 5 mm, steady, half swing.
    session.playControl = PlayControls::DEPTH;
    auto *context = new (std::nothrow) Start{claimScreen(), getMotorSafetyStatus().controlRevision};
    if (!context) return;
    if (!Tasks::startOperation(modeTask, "pressureHoldTask", 6 * configMINIMAL_STACK_SIZE, nullptr, context,
                               Tasks::operationTaskCore, 2)) {
        delete context;
        forceLimit::setPressureCapPercent(slackCapPercent);
    }
}

void press() {
    // The next control: Past, Motion, Swing.
    switch (session.playControl) {
        case PlayControls::DEPTH: session.playControl = PlayControls::SENSATION; break;
        case PlayControls::SENSATION: session.playControl = PlayControls::STROKE; break;
        default: session.playControl = PlayControls::DEPTH; break;
    }
}

void release() { releaseCount.fetch_add(1); }

void leave(bool unhome) {
    // No push at once; the task retracts and then posts PressureHoldLeft.
    slack();
    leaveUnhomes = unhome;
    leaveAsked = true;
}

bool leaving() { return leaveAsked.load(); }

void slack() { forceLimit::setPressureCapPercent(slackCapPercent); }

Status status() {
    portENTER_CRITICAL(&statusMux);
    const Status copy = shared;
    portEXIT_CRITICAL(&statusMux);
    return copy;
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "pressure", 8) != 0 || (command[8] != '\0' && command[8] != ' ')) return false;
    const char *rest = command + 8;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned hz = 0;
    if (sscanf(rest, "stream %u", &hz) == 1) {
        streamIntervalMs = hz == 0 ? 0 : 1000 / (hz > 50 ? 50 : hz);
        Serial.printf("PRESSURE_STREAM %u\n", hz > 50 ? 50 : hz);
        return true;
    }
#if defined(VERSIONDEV)
    float value = NAN;
    if (strcmp(rest, "enter") == 0) {
        const bool pressed = stateMachine != nullptr && stateMachine->is("menu.idle"_s) &&
                             pressMenuEntryForRemote(Menu::PressureHold);
        Serial.printf("RAD_PRESSURE_ENTER %s\n", pressed ? "ok" : "refused");
        return true;
    }
    if (strcmp(rest, "knob off") == 0) {
        knobOverride = NAN;
        announce();
        return true;
    }
    if (sscanf(rest, "knob %f", &value) == 1) {
        knobOverride = clampf(value, 0, 100);
        announce();
        return true;
    }
    if (sscanf(rest, "past %f", &value) == 1) {
        settings.depth = clampf(value, 0, 100);
        announce();
        return true;
    }
    if (sscanf(rest, "motion %f", &value) == 1) {
        settings.sensation = clampf(value, 0, 100);
        announce();
        return true;
    }
    if (sscanf(rest, "swing %f", &value) == 1) {
        settings.stroke = clampf(value, 0, 100);
        announce();
        return true;
    }
    if (strcmp(rest, "release") == 0) {
        release();
        Serial.println("RAD_PRESSURE_RELEASE");
        return true;
    }
    if (strcmp(rest, "leave") == 0) {
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        Serial.println("RAD_PRESSURE_LEAVE");
        return true;
    }
    char name[20] = {};
    if (sscanf(rest, "keeper %19s", name) == 1) {
        StallKeeper keeper;
        if (strcmp(name, "rewrite") == 0) keeper = StallKeeper::Rewrite;
        else if (strcmp(name, "relief") == 0) keeper = StallKeeper::Relief;
        else if (strcmp(name, "dither") == 0) keeper = StallKeeper::Dither;
        else if (strcmp(name, "none") == 0) keeper = StallKeeper::None;
        else {
            Serial.println("RAD_PRESSURE_ERROR keeper");
            return true;
        }
        keeperNow = static_cast<uint8_t>(keeper);
        announce();
        return true;
    }
    if (sscanf(rest, "set %19s %f", name, &value) == 2 && setConfig(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_PRESSURE_ERROR unknown");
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
    Serial.printf("PRESSURE,%u,%s,%.0f,%.1f,%u,%u,%d,%.2f,%.2f,%.2f,%.2f,%.2f,%s,%d,%u\n", static_cast<unsigned>(now),
                  phaseName(s.phase), s.pressure, std::isfinite(s.capPercent) ? s.capPercent : -1.0f,
                  static_cast<unsigned>(s.capRegister), static_cast<unsigned>(s.capKnown), s.forcePercent, s.lagMm,
                  std::isfinite(s.commandedMm) ? s.commandedMm : -1.0f,
                  std::isfinite(s.measuredMm) ? s.measuredMm : -1.0f, std::isfinite(s.contactMm) ? s.contactMm : -1.0f,
                  std::isfinite(s.targetMm) ? s.targetMm : -1.0f, s.relief ? "relief" : "-", s.halved ? 1 : 0,
                  static_cast<unsigned>(s.holdMs));
}

}  // namespace pressure_hold
