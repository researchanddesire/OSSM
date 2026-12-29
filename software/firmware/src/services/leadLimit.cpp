#include "leadLimit.h"

#include <Arduino.h>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "constants/Config.h"
#include "fast_code.h"
#include "hat_features.h"
#include "ossm/state/session.h"
#include "services/driveGuard.h"
#include "services/motorMotion.h"
#include "services/ossmHat.h"
#if defined(VERSIONDEV)
#include "constants/Pins.h"
#include "ossm/Events.h"
#include "ossm/play_controls/play_controls.h"
#include "ossm/state/ble.h"
#include "ossm/state/menu.h"
#include "ossm/state/state.h"
#include "services/board.h"

namespace sml = boost::sml;
using namespace sml;
#endif

namespace leadLimit {
namespace {

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
// Written on the esp_timer task (tick), read by the console task (under mux).
lead_limit::Governor governor;
Status snapshot;
// The last pass worked the lead out (esp_timer task only).
bool measuring = false;
// Off in an image without the feature, which can only show the lead.
std::atomic<bool> enabledFlag{hat_features::image.leadLimit};
std::atomic<bool> clearStatsOwed{false};
// A tuning change from the console, taken by the next tick.
lead_limit::Tuning pendingTuning;
std::atomic<bool> tuningOwed{false};

// Stream: the console task's own, but for whether one runs.
std::atomic<uint32_t> streamIntervalMs{0};
uint32_t streamedAtMs = 0;
uint32_t streamedSequence = 0;

#if defined(VERSIONDEV)
// The simulated obstacle (development builds): once the carriage is
// `fromMm` out in Warm Up Mode, the servo's cap is forced to `capRegister`
// for `holdMs` (0: until the carriage is back behind `fromMm`), then let go
// as if the obstacle moved away. Re-armed once the carriage is 5 mm back.
std::atomic<uint16_t> simCapRegister{0};
std::atomic<float> simFromMm{NAN};
std::atomic<uint32_t> simHoldMs{0};
// esp_timer task only.
bool simEngaged = false;
bool simSpent = false;
uint32_t simEngagedAtMs = 0;
#endif

bool needed() {
    return lead_limit::needed(session.warmUp, hat_features::image.leadLimit, streamIntervalMs.load() != 0);
}

// What `lead` and the stream show. The governor's record outlives the session.
void publish(Status s) {
    s.enabled = enabledFlag.load();
    s.freeLeadMm = governor.freeLeadMm();
    s.engagements = governor.engagements();
    s.peakLeadMm = governor.peakLeadMm();
    s.tuning = governor.tuning();
    portENTER_CRITICAL(&mux);
    snapshot = s;
    portEXIT_CRITICAL(&mux);
}

}  // namespace

// Until the axis itself has no limit: a mode that was just setting its own
// speed can still have put one there after the last pass took it back.
OSSM_FAST_CODE_WHOLE bool due() {
    return needed() || measuring || tuningOwed.load() || clearStatsOwed.load() || motorLeadLimited();
}

void tick(uint32_t nowMs, bool sampleValid, uint32_t sequence, float lagMm, float measuredMm, uint32_t measuredAtMs,
          float lagScale, bool strokeFrame) {
    if (tuningOwed.exchange(false)) {
        portENTER_CRITICAL(&mux);
        const lead_limit::Tuning tuning = pendingTuning;
        portEXIT_CRITICAL(&mux);
        governor.setTuning(tuning);
    }
    if (clearStatsOwed.exchange(false)) governor.clearStats();
    const bool wasMeasuring = measuring;
    measuring = needed();
    if (!measuring) {
        setMotorLeadLimitHz(0);
        publish(Status{});
        return;
    }
    // A new Warm Up session learns its free lead afresh.
    if (!wasMeasuring) governor.restart();

    FastAccelStepper *pulse = getMotorPulseStepper();
    lead_limit::Input in;
    in.nowMs = nowMs;
    in.sampleValid = sampleValid;
    in.sequence = sequence;
    in.lagMm = lagMm;
    in.measuredMm = measuredMm;
    in.measuredAtMs = measuredAtMs;
    in.lagScale = lagScale;
    const float stepsPerMm = Config::Driver::stepsPerMM;
    const bool active = strokeFrame && pulse != nullptr && pulse->isRampGeneratorActive() && !pulse->isStopping() &&
                        !driveGuard::braking();
    // `lead off` still reports the lead, for comparison.
    in.enabled = active && enabledFlag.load();
    if (pulse != nullptr) {
        // The Stroke Engine frame counts extension up: the pulse engine's
        // signed speed is already along the extension axis.
        in.commandedMmS = pulse->getCurrentSpeedInMilliHz() / 1000.0f / stepsPerMm;
    }
    in.wantedMmS = motorGuardedSpeedHz() / stepsPerMm;
    const lead_limit::Output out = governor.tick(in);
    uint32_t limitHz = 0;
    if (out.governing) {
        const float hz = out.speedLimitMmS * stepsPerMm;
        limitHz = hz < 1.0f ? 1 : static_cast<uint32_t>(hz + 0.5f);
    }
    setMotorLeadLimitHz(limitHz);

    Status s;
    s.active = active;
    s.governing = out.governing;
    s.leadMm = out.leadMm;
    s.allowedMm = out.allowedMm;
    s.limitMmS = out.speedLimitMmS;
    s.commandedMmS = in.commandedMmS;
    s.wantedMmS = in.wantedMmS;
    s.carriageMmS = out.carriageMmS;
    s.measuredMm = sampleValid ? measuredMm : NAN;
    s.sequence = sampleValid ? sequence : 0;
#if defined(VERSIONDEV)
    s.simCap = simEngaged ? simCapRegister.load() : 0;
#endif
    publish(s);
}

#if defined(VERSIONDEV)
uint16_t simulatedCap(uint32_t nowMs, bool sampleValid, float measuredMm) {
    const uint16_t reg = simCapRegister.load();
    const float from = simFromMm.load();
    if (reg == 0 || !std::isfinite(from) || !session.warmUp || !sampleValid || !std::isfinite(measuredMm)) {
        simEngaged = false;
        if (reg == 0) simSpent = false;
        return 0;
    }
    if (simSpent) {
        if (measuredMm < from - 5.0f) simSpent = false;
        return 0;
    }
    if (!simEngaged) {
        if (measuredMm < from) return 0;
        simEngaged = true;
        simEngagedAtMs = nowMs;
    }
    const uint32_t hold = simHoldMs.load();
    const bool over = hold != 0 ? nowMs - simEngagedAtMs >= hold : measuredMm < from - 1.0f;
    if (over) {
        simEngaged = false;
        simSpent = true;
        return 0;
    }
    return reg;
}
#endif

Status status() {
    portENTER_CRITICAL(&mux);
    Status s = snapshot;
    portEXIT_CRITICAL(&mux);
    s.enabled = enabledFlag.load();
    return s;
}

namespace {

void printNumber(const char *name, float value, const char *after = ",") {
    if (std::isfinite(value)) Serial.printf("\"%s\":%.2f%s", name, value, after);
    else Serial.printf("\"%s\":null%s", name, after);
}

void announce() {
    const Status s = status();
    Serial.printf("RAD_LEAD {\"enabled\":%s,\"active\":%s,\"governing\":%s,", s.enabled ? "true" : "false",
                  s.active ? "true" : "false", s.governing ? "true" : "false");
    printNumber("leadMm", s.leadMm);
    printNumber("allowedMm", s.allowedMm);
    printNumber("limitMmS", s.limitMmS);
    printNumber("commandedMmS", s.commandedMmS);
    printNumber("wantedMmS", s.wantedMmS);
    printNumber("carriageMmS", s.carriageMmS);
    printNumber("freeLeadMm", s.freeLeadMm);
    printNumber("peakLeadMm", s.peakLeadMm);
    Serial.printf("\"engagements\":%lu,", static_cast<unsigned long>(s.engagements));
    Serial.printf("\"tuning\":{");
    printNumber("leadMm", s.tuning.leadMm);
    printNumber("gainPerSecond", s.tuning.gainPerSecond);
    printNumber("engageRoomMm", s.tuning.engageRoomMm);
    printNumber("trailSecondsOfSpeed", s.tuning.trailSecondsOfSpeed);
    printNumber("creepMmS", s.tuning.creepMmS);
    printNumber("freeShare", s.tuning.freeShare);
    printNumber("learnSeconds", s.tuning.learnSeconds);
    printNumber("smoothSeconds", s.tuning.speedSmoothingSeconds);
    printNumber("marginShare", s.tuning.marginShare);
    printNumber("floorShare", s.tuning.floorShare);
    printNumber("fallMmS2", s.tuning.fallMmS2);
    printNumber("riseMmS2", s.tuning.riseMmS2);
    Serial.printf("\"turnExcuseMs\":%lu,", static_cast<unsigned long>(s.tuning.turnExcuseMs));
    Serial.printf("\"graceMs\":%lu},", static_cast<unsigned long>(s.tuning.graceMs));
#if defined(VERSIONDEV)
    Serial.printf("\"sim\":{\"capPercent\":%.1f,", simCapRegister.load() / 10.0f);
    printNumber("fromMm", simFromMm.load());
    Serial.printf("\"holdMs\":%lu,\"engaged\":%s}}\n", static_cast<unsigned long>(simHoldMs.load()),
                  s.simCap != 0 ? "true" : "false");
#else
    Serial.printf("\"sim\":null}\n");
#endif
}

#if defined(VERSIONDEV)
bool setTuning(const char *name, float value) {
    lead_limit::Tuning t = status().tuning;
    if (strcmp(name, "mm") == 0) t.leadMm = value;
    else if (strcmp(name, "gain") == 0) t.gainPerSecond = value;
    else if (strcmp(name, "engage") == 0) t.engageRoomMm = value;
    else if (strcmp(name, "trail") == 0) t.trailSecondsOfSpeed = value;
    else if (strcmp(name, "creep") == 0) t.creepMmS = value;
    else if (strcmp(name, "free") == 0) t.freeShare = value;
    else if (strcmp(name, "learn") == 0) t.learnSeconds = value;
    else if (strcmp(name, "smooth") == 0) t.speedSmoothingSeconds = value;
    else if (strcmp(name, "margin") == 0) t.marginShare = value;
    else if (strcmp(name, "floor") == 0) t.floorShare = value;
    else if (strcmp(name, "fall") == 0) t.fallMmS2 = value;
    else if (strcmp(name, "rise") == 0) t.riseMmS2 = value;
    else if (strcmp(name, "turn") == 0 && value >= 0) t.turnExcuseMs = static_cast<uint32_t>(value);
    else if (strcmp(name, "grace") == 0 && value >= 0) t.graceMs = static_cast<uint32_t>(value);
    else return false;
    t = lead_limit::sanitized(t);
    portENTER_CRITICAL(&mux);
    pendingTuning = t;
    snapshot.tuning = t;
    portEXIT_CRITICAL(&mux);
    tuningOwed = true;
    return true;
}
#endif

}  // namespace

bool consoleCommand(const char *command) {
    if (strncmp(command, "lead", 4) != 0 || (command[4] != '\0' && command[4] != ' ')) return false;
    const char *rest = command + 4;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned hz = 0;
    if (sscanf(rest, "stream %u", &hz) == 1) {
        if (hz > 50) hz = 50;
        streamIntervalMs = hz == 0 ? 0 : 1000 / hz;
        streamedSequence = 0;
        Serial.printf("LEAD_STREAM %u\n", hz);
        if (hz != 0)
            Serial.println("LEAD_COLUMNS ms,sequence,governing,leadMm,allowedMm,limitMmS,commandedMmS,wantedMmS,"
                           "carriageMmS,measuredMm,simCapPercent,freeLeadMm");
        return true;
    }
    if (strcmp(rest, "reset") == 0) {
        clearStatsOwed = true;
        Serial.println("RAD_LEAD_RESET");
        return true;
    }
#if defined(VERSIONDEV)
    if (strcmp(rest, "on") == 0 || strcmp(rest, "off") == 0) {
        enabledFlag = rest[1] == 'n';
        announce();
        return true;
    }
    if (strcmp(rest, "defaults") == 0) {
        portENTER_CRITICAL(&mux);
        pendingTuning = lead_limit::Tuning{};
        snapshot.tuning = pendingTuning;
        portEXIT_CRITICAL(&mux);
        tuningOwed = true;
        announce();
        return true;
    }
    // A scripted Warm Up session, as a Bluetooth controller that does not
    // use the knob as a limit would start one: from the menu, at `speed`.
    float speed = NAN;
    if (sscanf(rest, "play %f", &speed) == 1) {
        bool pressed = false;
        if (stateMachine != nullptr && stateMachine->is("menu.idle"_s) && speed >= 0 && speed <= 100) {
            USE_SPEED_KNOB_AS_LIMIT = false;
            writeBleSpeed(0, true);
            bleState.startingUnderBluetoothSpeed = true;
            pressed = pressMenuEntryForRemote(Menu::WarmUp);
            bleState.startingUnderBluetoothSpeed = false;
            if (pressed) writeBleSpeed(speed, true);
            else USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
        }
        Serial.printf("RAD_LEAD_PLAY %s\n", pressed ? "ok" : "refused");
        return true;
    }
    // The stroke window for a scripted session, as Bluetooth set:depth and
    // set:stroke would set it (percent of the rail): `lead play` keeps
    // whatever the session has, and a short stroke cannot judge free travel.
    float depth = NAN, stroke = NAN;
    if (sscanf(rest, "window %f %f", &depth, &stroke) == 2 && depth >= 0 && depth <= 100 && stroke >= 0 &&
        stroke <= 100) {
        play_controls::setRemoteControl(PlayControls::DEPTH, depth);
        play_controls::setRemoteControl(PlayControls::STROKE, stroke);
        Serial.printf("RAD_LEAD_WINDOW %.1f %.1f\n", depth, stroke);
        return true;
    }
    if (sscanf(rest, "speed %f", &speed) == 1 && speed >= 0 && speed <= 100) {
        writeBleSpeed(speed, true);
        Serial.printf("RAD_LEAD_SPEED %.1f\n", speed);
        return true;
    }
    if (strcmp(rest, "stop") == 0) {
        writeBleSpeed(0, true);
        if (stateMachine != nullptr) stateMachine->process_event(ReturnToMenu{});
        USE_SPEED_KNOB_AS_LIMIT = Pins::Remote::hasSpeedKnob;
        Serial.println("RAD_LEAD_STOP");
        return true;
    }
    if (strcmp(rest, "sim off") == 0) {
        simCapRegister = 0;
        announce();
        return true;
    }
    float capPercent = NAN, fromMm = NAN;
    unsigned holdMs = 0;
    const int got = sscanf(rest, "sim %f %f %u", &capPercent, &fromMm, &holdMs);
    if (got >= 2) {
        if (!(capPercent >= 1 && capPercent <= 60) || !(fromMm > 0)) {
            Serial.println("RAD_LEAD_ERROR sim wants capPercent 1-60, fromMm > 0");
            return true;
        }
        // Units digit 0, like every cap this firmware writes.
        const uint16_t reg = static_cast<uint16_t>(std::lround(capPercent)) * 10;
        simFromMm = fromMm;
        simHoldMs = got >= 3 ? holdMs : 0;
        simCapRegister = reg;
        announce();
        return true;
    }
    char name[8] = {};
    float value = NAN;
    if (sscanf(rest, "%7s %f", name, &value) == 2 && setTuning(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_LEAD_ERROR unknown");
    return true;
}

bool consoleBusy() { return streamIntervalMs.load() != 0; }

void consolePoll() {
    const uint32_t intervalMs = streamIntervalMs.load();
    if (intervalMs == 0) return;
    const uint32_t now = millis();
    if (now - streamedAtMs < intervalMs) return;
    const Status s = status();
    if (s.sequence == 0 || s.sequence == streamedSequence) return;
    streamedSequence = s.sequence;
    streamedAtMs = now;
    Serial.printf("LEAD,%lu,%lu,%d,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%.2f\n", static_cast<unsigned long>(now),
                  static_cast<unsigned long>(s.sequence), s.governing ? 1 : 0, s.leadMm, s.allowedMm, s.limitMmS,
                  s.commandedMmS, s.wantedMmS, s.carriageMmS, s.measuredMm, s.simCap / 10.0f, s.freeLeadMm);
}

}  // namespace leadLimit
