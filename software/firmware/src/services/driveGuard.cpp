#include "driveGuard.h"

#include <Arduino.h>
#include <esp_timer.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "constants/Config.h"
#include "fast_code.h"
#include "forceLimit.h"
#include "motor.h"
#include "motor_safety_text.h"
#include "ossmHat.h"

namespace driveGuard {
namespace {

using namespace drive_guard;

constexpr uint32_t tickUs = 20000;  // a telemetry reading arrives about every 20 ms
constexpr float mmPerRevolution = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;
constexpr float maxMmS = Config::Driver::maxSpeedMmPerSecond;

esp_timer_handle_t timer = nullptr;

// Everything below belongs to the timer, except what is atomic or under mux.
ThermalGuard thermal;
SupplyGuard supply;
ReachFit reach;
SpeedCeiling ceiling;
AlarmWatch alarms;
uint32_t lastSequence = 0;
bool hotStopSent = false;
bool wasPlaying = false;

std::atomic<bool> playing{false};
std::atomic<bool> brakingNow{false};
std::atomic<uint32_t> ceilingHz{0};
std::atomic<float> share{1.0f};
std::atomic<uint32_t> slowedAtMs{0};  // 0 = not since play began
std::atomic<uint32_t> generation{0};
std::atomic<uint8_t> stopPending{static_cast<uint8_t>(Stop::None)};
std::atomic<bool> hotNow{false};
std::atomic<int> appliedCapPercent{100};

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
Status shared;            // under mux
char alarmPage[motor_safety_text::alarmTextSize] = {}; // under mux
bool resetAsked = false;  // under mux

// Development builds: readings replaced for a scripted test (guard sim).
std::atomic<float> simTempC{NAN};
std::atomic<float> simVolts{NAN};
std::atomic<int> simAlarm{-1};
// Development builds: thresholds changed over USB serial (guard set),
// copied by the timer.
std::atomic<bool> configChanged{false};
ThermalConfig pendingThermal;  // under mux
SupplyConfig pendingSupply;    // under mux

struct Reading {
    uint32_t sequence = 0;
    float tempC = NAN;
    float volts = NAN;
    float dutyPercent = NAN;
    float speedMmS = NAN;
    uint16_t alarm = 0;
};

bool readHat(Reading &out) {
#if OSSM_HAT_SERIAL_BACKEND
    OssmHatTelemetry sample;
    if (!readOssmHatTelemetry(sample)) return false;
    out.sequence = sample.sequence;
    out.tempC = sample.temperatureC;
    out.volts = sample.voltageVolts;
    out.dutyPercent = sample.outputPercent;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.alarm = sample.alarm;
#else
    const auto sample = ossm_hat::telemetry();
    if (millis() - sample.sampledMs > 100) return false;
    out.sequence = sample.sampledMs;
    out.tempC = sample.temperatureC;
    out.volts = sample.voltage;
    out.dutyPercent = sample.outputPercent;
    out.speedMmS = sample.speedRpm / 60.0f * mmPerRevolution;
    out.alarm = sample.alarm;
#endif
    return true;
}

void publishLimits(bool limiting, float ceilingMmS, float accel) {
    const uint32_t hz = limiting && ceilingMmS < maxMmS - 0.5f
                            ? static_cast<uint32_t>(ceilingMmS * Config::Driver::stepsPerMM)
                            : 0;
    const float s = limiting ? std::round(accel * 100.0f) / 100.0f : 1.0f;
    const uint32_t oldHz = ceilingHz.load();
    // A new generation only for a change that matters: a percent of speed or
    // of acceleration. Each makes the next move put its speed again.
    const bool speedChanged = (hz == 0) != (oldHz == 0) ||
                              (hz != 0 && std::fabs(static_cast<float>(hz) - oldHz) > 0.01f * oldHz);
    const bool shareChanged = std::fabs(s - share.load()) >= 0.01f;
    if (speedChanged) ceilingHz = hz;
    if (shareChanged) share = s;
    if (speedChanged || shareChanged) generation.fetch_add(1);
}

// A new alarm stops what plays. Rare, so this stays in flash.
__attribute__((noinline)) void stopForAlarm(uint16_t code) {
    char text[sizeof(alarmPage)];
    motor_safety_text::forAlarm(code, text, sizeof(text));
    portENTER_CRITICAL(&mux);
    memcpy(alarmPage, text, sizeof(alarmPage));
    portEXIT_CRITICAL(&mux);
    stopPending = static_cast<uint8_t>(Stop::Alarm);
    Serial.printf("RAD_DRIVE_ALARM code=0x%02X id=%s\n", code, describeAlarm(code).id);
}

// Every 20 ms, in every mode and at rest.
OSSM_FAST_CODE_WHOLE void tick(void *) {
    if (!motor::hasHat()) {
        // The OSSM ALT loses its HAT when the servo stops answering. The motor
        // is as hot as before, so its limits stay until play ends.
        if (!playing.load()) publishLimits(false, maxMmS, 1.0f);
        return;
    }
    const uint32_t now = millis();
    if (configChanged.exchange(false)) {
        portENTER_CRITICAL(&mux);
        const ThermalConfig t = pendingThermal;
        const SupplyConfig s = pendingSupply;
        portEXIT_CRITICAL(&mux);
        thermal.setConfig(t);
        supply.setConfig(s);
    }
    portENTER_CRITICAL(&mux);
    const bool reset = resetAsked;
    resetAsked = false;
    portEXIT_CRITICAL(&mux);
    if (reset) {
        reach.reset();
        thermal = ThermalGuard(thermal.config());
        supply = SupplyGuard(supply.config());
    }

    Reading r;
    const bool fresh = readHat(r) && r.sequence != lastSequence;
    const bool simulated = std::isfinite(simTempC.load()) || std::isfinite(simVolts.load()) ||
                           simAlarm.load() >= 0;
    if (fresh) {
        lastSequence = r.sequence;
        if (std::isfinite(simTempC.load())) r.tempC = simTempC.load();
        if (std::isfinite(simVolts.load())) r.volts = simVolts.load();
        if (simAlarm.load() >= 0) r.alarm = static_cast<uint16_t>(simAlarm.load());
        thermal.update(r.tempC, now);
        supply.update(r.volts, now);
        reach.sample(r.dutyPercent, r.volts, r.speedMmS);
    }

    const bool isPlaying = playing.load();
    if (isPlaying && !wasPlaying) {
        // A new play session: a motor still hot or still in alarm stops it
        // again at once.
        hotStopSent = false;
        alarms.reset();
    }
    wasPlaying = isPlaying;

    uint16_t alarmCode = alarms.code();
    if (fresh) {
        const bool news = alarms.update(r.alarm);
        alarmCode = r.alarm;
        if (news && isPlaying) stopForAlarm(alarmCode);
    }

    const Thermal level = thermal.level();
    hotNow = level == Thermal::Hot;
    if (level != Thermal::Hot) hotStopSent = false;
    else if (isPlaying && !hotStopSent) {
        hotStopSent = true;
        // An alarm wins: it is the more serious page.
        uint8_t expected = static_cast<uint8_t>(Stop::None);
        stopPending.compare_exchange_strong(expected, static_cast<uint8_t>(Stop::CoolDown));
        Serial.printf("RAD_DRIVE_GUARD_STOP tempC=%.1f\n", thermal.temperatureC());
    }

    const int capPercent = thermal.capPercent();
    if (appliedCapPercent.exchange(capPercent) != capPercent) forceLimit::setGuardPercent(capPercent);

    const float supplyTop = supply.topSpeedMmS(maxMmS);
    const float wanted = std::min(maxMmS * thermal.speedShare(), supplyTop);
    const float ceilingMmS = ceiling.update(wanted, now);
    publishLimits(isPlaying, ceilingMmS, supply.accelShare());

    NoticeInput in;
    in.alarm = alarmCode;
    in.thermal = level;
    in.softening = supply.softening();
    in.lowSupply = supply.low();
    in.topSpeedCapped = supplyTop < maxMmS - 0.5f;

    Status out;
    out.available = true;
    out.playing = isPlaying;
    out.temperatureC = thermal.temperatureC();
    out.peakC = thermal.peakC();
    out.settledVolts = supply.settledVolts();
    out.peakVolts = supply.peakVolts();
    out.maxPeakVolts = supply.maxPeakVolts();
    out.alarm = alarmCode;
    out.alarms = alarms.count();
    out.derateFromC = thermal.config().derateFromC;
    out.stopC = thermal.config().stopC;
    out.resumeC = thermal.config().resumeC;
    out.thermal = level;
    out.notice = notice(in);
    out.thermalSpeedShare = thermal.speedShare();
    out.capPercent = capPercent;
    out.supplyTopMmS = supplyTop;
    out.ceilingMmS = ceilingMmS;
    out.maxMmS = maxMmS;
    out.accelShare = supply.accelShare();
    out.lowSupply = supply.low();
    out.fitReachMmSPerVolt = reach.mmSPerVolt();
    out.fitSpeedMmS = reach.speedMmS();
    out.fitVolts = reach.volts();
    out.fitSamples = reach.samples();
    out.simulated = simulated;
    portENTER_CRITICAL(&mux);
    shared = out;
    portEXIT_CRITICAL(&mux);
}

// ---------------------------------------------------------------- serial

uint32_t streamIntervalMs = 0;
uint32_t streamedAtMs = 0;

const char *flag(bool v) { return v ? "true" : "false"; }

void printNumber(const char *name, float value, const char *after = ",") {
    if (std::isfinite(value)) Serial.printf("\"%s\":%.4g%s", name, value, after);
    else Serial.printf("\"%s\":null%s", name, after);
}

void announce() {
    const Status s = status();
    const AlarmInfo a = describeAlarm(s.alarm);
    Serial.printf("RAD_DRIVE_GUARD {\"available\":%s,\"playing\":%s,\"simulated\":%s,", flag(s.available),
                  flag(s.playing), flag(s.simulated));
    char header[24];
    headerText(header, sizeof(header));
    Serial.printf("\"notice\":\"%s\",\"thermal\":\"%s\",\"header\":\"%s\",", noticeId(s.notice),
                  thermalName(s.thermal), header);
    printNumber("tempC", s.temperatureC);
    printNumber("peakC", s.peakC);
    printNumber("volts", s.settledVolts);
    printNumber("peakVolts", s.peakVolts);
    printNumber("maxPeakVolts", s.maxPeakVolts);
    Serial.printf("\"alarm\":%u,\"alarmId\":\"%s\",\"alarms\":%lu,", s.alarm, a.id,
                  static_cast<unsigned long>(s.alarms));
    Serial.printf("\"speedShare\":%.3f,\"capPercent\":%d,\"supplyTopMmS\":%.0f,\"ceilingMmS\":%.0f,"
                  "\"maxMmS\":%.0f,\"ceilingHz\":%lu,\"accelShare\":%.3f,\"lowSupply\":%s,",
                  s.thermalSpeedShare, s.capPercent, s.supplyTopMmS, s.ceilingMmS, s.maxMmS,
                  static_cast<unsigned long>(speedCeilingHz()), accelShare(), flag(s.lowSupply));
    Serial.printf("\"forceGuardPercent\":%d,", forceLimit::guardPercent());
    Serial.printf("\"fit\":{");
    printNumber("reachMmSPerVolt", s.fitReachMmSPerVolt);
    printNumber("speedMmS", s.fitSpeedMmS);
    printNumber("volts", s.fitVolts);
    Serial.printf("\"samples\":%lu},", static_cast<unsigned long>(s.fitSamples));
    portENTER_CRITICAL(&mux);
    const ThermalConfig t = pendingThermal;
    const SupplyConfig c = pendingSupply;
    portEXIT_CRITICAL(&mux);
    Serial.printf("\"config\":{\"warn\":%.1f,\"derate\":%.1f,\"full\":%.1f,\"stop\":%.1f,\"resume\":%.1f,"
                  "\"minspeed\":%.2f,\"mincap\":%d,\"reach\":%.2f,\"soften\":%.1f,\"softfull\":%.1f,"
                  "\"minaccel\":%.2f,\"low\":%.1f}}\n",
                  t.warnC, t.derateFromC, t.derateFullC, t.stopC, t.resumeC, t.minSpeedShare, t.minCapPercent,
                  c.reachMmSPerVolt, c.softenFromVolts, c.softenFullVolts, c.minAccelShare, c.lowWarnVolts);
}

void streamLine(const Status &s) {
    // Columns in docs/drive-guard.md.
    Serial.printf("DRIVE_GUARD,%lu,%d,%.1f,%s,%.2f,%.2f,%u,%.0f,%.0f,%.2f,%d,%s,%d\n",
                  static_cast<unsigned long>(millis()), s.playing ? 1 : 0, s.temperatureC,
                  thermalName(s.thermal), s.settledVolts, s.peakVolts, s.alarm, s.ceilingMmS, s.supplyTopMmS,
                  s.accelShare, s.capPercent, noticeId(s.notice), s.simulated ? 1 : 0);
}

#if defined(VERSIONDEV)
bool setConfig(const char *name, float value) {
    if (!std::isfinite(value)) return false;
    portENTER_CRITICAL(&mux);
    ThermalConfig t = pendingThermal;
    SupplyConfig c = pendingSupply;
    portEXIT_CRITICAL(&mux);
    if (strcmp(name, "warn") == 0) t.warnC = value;
    else if (strcmp(name, "derate") == 0) t.derateFromC = value;
    else if (strcmp(name, "full") == 0) t.derateFullC = value;
    else if (strcmp(name, "stop") == 0) t.stopC = value;
    else if (strcmp(name, "resume") == 0) t.resumeC = value;
    else if (strcmp(name, "minspeed") == 0 && value > 0 && value <= 1) t.minSpeedShare = value;
    else if (strcmp(name, "mincap") == 0 && value >= 0 && value <= 100) t.minCapPercent = static_cast<int>(value);
    else if (strcmp(name, "reach") == 0 && value > 0) c.reachMmSPerVolt = value;
    else if (strcmp(name, "soften") == 0) c.softenFromVolts = value;
    else if (strcmp(name, "softfull") == 0) c.softenFullVolts = value;
    else if (strcmp(name, "minaccel") == 0 && value > 0 && value <= 1) c.minAccelShare = value;
    else if (strcmp(name, "low") == 0) c.lowWarnVolts = value;
    else return false;
    portENTER_CRITICAL(&mux);
    pendingThermal = t;
    pendingSupply = c;
    portEXIT_CRITICAL(&mux);
    configChanged = true;
    return true;
}
#endif

}  // namespace

void begin() {
    if (timer != nullptr) return;
    esp_timer_create_args_t arguments = {};
    arguments.callback = tick;
    arguments.dispatch_method = ESP_TIMER_TASK;
    arguments.name = "driveGuard";
    if (esp_timer_create(&arguments, &timer) != ESP_OK) {
        timer = nullptr;
        ESP_LOGE("DriveGuard", "Could not create the drive guard timer");
        return;
    }
    if (esp_timer_start_periodic(timer, tickUs) != ESP_OK)
        ESP_LOGE("DriveGuard", "Could not start the drive guard timer");
}

void setPlaying(bool value) {
    slowedAtMs = 0;
    playing = value;
}

void noteSlowed() {
    const uint32_t now = millis();
    slowedAtMs = now != 0 ? now : 1;
}

uint32_t speedCeilingHz() { return playing.load() ? ceilingHz.load() : 0; }

float accelShare() { return playing.load() ? share.load() : 1.0f; }

void setBraking(bool value) { brakingNow = value; }

bool braking() { return brakingNow.load(); }

uint32_t limitsGeneration() { return generation.load(); }

Stop takeStop() { return static_cast<Stop>(stopPending.exchange(static_cast<uint8_t>(Stop::None))); }

void putBackStop(Stop stop) {
    uint8_t expected = static_cast<uint8_t>(Stop::None);
    stopPending.compare_exchange_strong(expected, static_cast<uint8_t>(stop));
}

const char *alarmText() {
    static char copy[sizeof(alarmPage)];
    portENTER_CRITICAL(&mux);
    memcpy(copy, alarmPage, sizeof(copy));
    portEXIT_CRITICAL(&mux);
    return copy;
}

bool hot() { return hotNow.load(); }

Status status() {
    portENTER_CRITICAL(&mux);
    Status out = shared;
    portEXIT_CRITICAL(&mux);
    if (!motor::hasHat()) out.available = false;
    return out;
}

void headerText(char *out, unsigned size) {
    const Status s = status();
    const uint32_t at = slowedAtMs.load();
    const SlowedBy slowed = at != 0 && millis() - at < slowedHoldMs
                                ? slowedBy(s.maxMmS * s.thermalSpeedShare, s.supplyTopMmS, s.maxMmS)
                                : SlowedBy::Nothing;
    // The servo went silent: only the limits it left behind are worth a header.
    if (!s.available && slowed == SlowedBy::Nothing) {
        if (size) out[0] = '\0';
        return;
    }
    const bool softening = slowed == SlowedBy::Nothing && s.notice == Notice::Softening;
    drive_guard::headerText(s.notice, slowed, s.temperatureC, softening ? s.peakVolts : s.settledVolts, out, size);
}

bool consoleCommand(const char *command) {
    if (strncmp(command, "guard", 5) != 0 || (command[5] != '\0' && command[5] != ' ')) return false;
    const char *rest = command + 5;
    while (*rest == ' ') ++rest;
    if (*rest == '\0') {
        announce();
        return true;
    }
    unsigned hz = 0;
    if (sscanf(rest, "stream %u", &hz) == 1) {
        streamIntervalMs = hz == 0 ? 0 : 1000 / (hz > 50 ? 50 : hz);
        Serial.printf("DRIVE_GUARD_STREAM %u\n", hz > 50 ? 50 : hz);
        return true;
    }
    if (strcmp(rest, "reset") == 0) {
        portENTER_CRITICAL(&mux);
        resetAsked = true;
        portEXIT_CRITICAL(&mux);
        Serial.println("RAD_DRIVE_GUARD_RESET");
        return true;
    }
#if defined(VERSIONDEV)
    float value = NAN;
    if (strcmp(rest, "sim off") == 0) {
        simTempC = NAN;
        simVolts = NAN;
        simAlarm = -1;
        announce();
        return true;
    }
    if (sscanf(rest, "sim temp %f", &value) == 1) {
        simTempC = value;
        announce();
        return true;
    }
    if (sscanf(rest, "sim volts %f", &value) == 1) {
        simVolts = value;
        announce();
        return true;
    }
    int code = 0;
    if (sscanf(rest, "sim alarm %i", &code) == 1) {
        simAlarm = code < 0 ? -1 : (code & 0xFFFF);
        announce();
        return true;
    }
    char name[12] = {};
    if (sscanf(rest, "set %11s %f", name, &value) == 2 && setConfig(name, value)) {
        announce();
        return true;
    }
#endif
    Serial.println("RAD_DRIVE_GUARD_ERROR unknown");
    return true;
}

void benchHeat(int celsius, int percent) {
    portENTER_CRITICAL(&mux);
    pendingThermal.minSpeedShare = celsius > 0 ? percent / 100.0f : ThermalConfig{}.minSpeedShare;
    portEXIT_CRITICAL(&mux);
    configChanged = true;
    simTempC = celsius > 0 ? static_cast<float>(celsius) : NAN;
    announce();
}

void consolePoll() {
    if (streamIntervalMs == 0) return;
    const uint32_t now = millis();
    if (now - streamedAtMs < streamIntervalMs) return;
    streamedAtMs = now;
    streamLine(status());
}

}  // namespace driveGuard
