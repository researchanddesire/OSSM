#include "telemetryStream.h"

// Development builds, or any build with -D OSSM_TELEPLOT. Staging and
// production builds get the no-op below: no command, no RAM.
#if defined(VERSIONDEV) || defined(OSSM_TELEPLOT)

#include <Arduino.h>
#include <cmath>
#include "constants/Config.h"
#include "services/forceLimit.h"
#include "services/motorFeedback.h"
#include "services/motorMotion.h"
#include "services/ossmHat.h"
#include "services/stepper.h"
#include "homing_logic.h"
#include "teleplot_logic.h"

namespace telemetryStream {
namespace {

// Only the serial console task touches these.
bool on = false;
uint32_t intervalMs = teleplot::defaultIntervalMs;
uint32_t nextSampleMs = 0;
uint32_t lastConfigMs = 0;

// Encoder revolutions to carriage millimetres: one pulley turn.
constexpr float mmPerRev = Config::Driver::pulleyToothCount * Config::Driver::beltPitchMm;

// Carriage numbers are printed with extension positive. The Stroke Engine
// frame counts the extension up, the native frame counts it down, and native
// pulses count the encoder up (Config::Hat::countsPerPulse).
float extensionAxis() { return stepperFrame == StepperFrame::StrokeEngine ? 1.0f : -1.0f; }

void sample(uint32_t now) {
    // Static: the console task's stack is small (3.5 KB outside development).
    static char out[640];
    size_t used = 0;
    out[0] = '\0';
    const float axis = extensionAxis();

    OssmHatTelemetry hat;
    if (readOssmHatTelemetry(hat)) {
        const uint32_t at = hat.updatedAtMs;
        used = teleplot::append(out, sizeof(out), used, "amps", at, hat.currentAmps, 3);
        used = teleplot::append(out, sizeof(out), used, "outPct", at, hat.outputPercent, 1);
        // Winding current: the 0x0F supply reading over the output duty
        // (stall test on PR 123). Meaningless at low duty, so left out there.
        if (hat.outputPercent >= 15.0f)
            used = teleplot::append(out, sizeof(out), used, "windA", at,
                                    hat.currentAmps / (hat.outputPercent / 100.0f), 2);
        // Encoder up is native-frame up, which is the extension's down.
        used = teleplot::append(out, sizeof(out), used, "velMms", at,
                                -hat.speedRpm / 60.0f * mmPerRev, 1);
        used = teleplot::append(out, sizeof(out), used, "alarm", at, hat.alarm, 0);
    }

    MotorPositionSample measured;
    if (readMotorPositionSample(measured))
        used = teleplot::append(out, sizeof(out), used, "posMm", measured.sampledAtMs,
                                axis * measured.positionMm, 2);

    if (FastAccelStepper *pulse = getMotorPulseStepper()) {
        used = teleplot::append(out, sizeof(out), used, "cmdMm", now,
                                axis * pulse->getCurrentPosition() / Config::Driver::stepsPerMM, 2);
        used = teleplot::append(out, sizeof(out), used, "cmdVelMms", now,
                                axis * pulse->getCurrentSpeedInMilliHz() / 1000.0f /
                                    Config::Driver::stepsPerMM,
                                1);
    }

    const forceLimit::Status force = forceLimit::status();
    if (force.available) {
        used = teleplot::append(out, sizeof(out), used, "lagMm", now, force.lagMm, 2);
        if (force.capPercent > 0)
            used = teleplot::append(out, sizeof(out), used, "capPct", now, force.capPercent, 1);
        used = teleplot::append(out, sizeof(out), used, "pressing", now, force.pressing ? 1 : 0, 0);
    }

#if OSSM_HAT_SERIAL_BACKEND
    // The full register read the HAT reader already makes once a second
    // (more often while homing): tuning values and the drive's own
    // following error. Printed once per new read, at its own time.
    OssmHatDriveConfig config;
    if (readOssmHatDriveConfig(config) && config.observedAtMs != lastConfigMs) {
        lastConfigMs = config.observedAtMs;
        const uint32_t at = config.observedAtMs;
        const auto word = [&](uint8_t reg) {
            return static_cast<float>(teleplot::registerWord(config.frame, sizeof(config.frame), reg));
        };
        // Target minus carriage in encoder counts, which count the extension
        // down: negated, it reads like lagMm (commanded minus measured).
        const int32_t lagCounts = homing_logic::followingErrorCounts(
            teleplot::registerWord(config.frame, sizeof(config.frame), homing_logic::followingErrorRegister),
            teleplot::registerWord(config.frame, sizeof(config.frame), homing_logic::followingErrorRegister + 1));
        used = teleplot::append(out, sizeof(out), used, "drvLagMm", at,
                                -static_cast<float>(lagCounts / (Config::Hat::countsPerPulse *
                                                                  Config::Driver::stepsPerMM)),
                                2);
        used = teleplot::append(out, sizeof(out), used, "spd05", at, word(0x05), 0);
        used = teleplot::append(out, sizeof(out), used, "int06", at, word(0x06), 0);
        used = teleplot::append(out, sizeof(out), used, "pos07", at, word(0x07), 0);
        used = teleplot::append(out, sizeof(out), used, "acc03", at, word(0x03), 0);
        used = teleplot::append(out, sizeof(out), used, "cap18", at, word(0x18) / 10.0f, 1);
        if (readOssmHatTelemetry(hat)) {
            used = teleplot::append(out, sizeof(out), used, "tempC", hat.updatedAtMs, hat.temperatureC, 1);
            used = teleplot::append(out, sizeof(out), used, "volts", hat.updatedAtMs, hat.voltageVolts, 1);
        }
    }
#endif

    // One write per sample, so another task's line never lands inside it.
    if (used) Serial.write(reinterpret_cast<const uint8_t *>(out), used);
}

}  // namespace

bool command(const char *line) {
    teleplot::Command parsed;
    if (!teleplot::parseCommand(line, parsed)) return false;
    on = parsed.on;
    if (on) intervalMs = parsed.intervalMs;
    nextSampleMs = millis();
    lastConfigMs = 0;
    if (on) Serial.printf("TELEPLOT on every %lu ms\n", static_cast<unsigned long>(intervalMs));
    else Serial.print("TELEPLOT off\n");
    return true;
}

bool busy() { return on; }

void poll() {
    if (!on) return;
    const uint32_t now = millis();
    // The console loop wakes every 20 ms or a little more, so a 50 ms
    // interval is met as 40 and 60 ms steps that average 50: the next
    // sample is due one interval after the last one was due, not after it
    // was printed. Far behind (the port blocked), start again from now.
    if (static_cast<int32_t>(now - nextSampleMs) < 0) return;
    nextSampleMs += intervalMs;
    if (static_cast<int32_t>(now - nextSampleMs) >= 0) nextSampleMs = now + intervalMs;
    sample(now);
}

}  // namespace telemetryStream

#else

namespace telemetryStream {
bool command(const char *) { return false; }
void poll() {}
bool busy() { return false; }
}  // namespace telemetryStream

#endif
