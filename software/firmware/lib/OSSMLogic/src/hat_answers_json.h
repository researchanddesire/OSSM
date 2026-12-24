#pragma once

// What RAD BLE answers about the OSSM HAT's features: setting.read and
// sensor.read in services/communication/rad_ble.cpp.
//
// One answer holds 509 bytes. Its envelope, with a ten-digit request ID and
// the longest state name twice, takes 162 of them (pattern_catalog_json.h). A
// longer answer never arrives: the reader gets "response_too_large" in its
// place. So a reading is given to the digits it is worth, and
// test_hat_answers builds each answer at its longest.

#include <ArduinoJson.h>

#include <cmath>

#include "auto_depth_logic.h"
#include "drive_guard_logic.h"
#include "pressure_hold_logic.h"
#include "teach_logic.h"

namespace hat_answers {

constexpr size_t mostBytes = 509 - 162;

// `steps` to one unit: 10 keeps tenths. NAN stays NAN, which JSON calls null.
inline float rounded(float value, float steps = 10.0f) { return std::round(value * steps) / steps; }

// motion.forceLimit. R&D Ops reads it while a HAT is checked, with the motor
// pressing at the limit: the longest answer of all.
template <typename Status>
void forceLimit(JsonDocument &answer, const Status &force, int load) {
    answer["value"] = force.percent;
    answer["available"] = force.available;
    answer["load"] = load;
    answer["ceilingAmps"] = rounded(force.ceilingAmps, 1000);
    answer["motorAmps"] = rounded(force.amps, 1000);
    answer["speedScale"] = force.speedScale;
    answer["yields"] = force.yields;
    // Enforced by the servo's own output cap (services/forceLimit.h).
    answer["inMotor"] = force.inMotor;
    answer["capPercent"] = rounded(force.capPercent);
    answer["ownCapPercent"] = rounded(force.ownCapPercent);
    answer["floorPercent"] = rounded(force.floorPercent);
    answer["pressing"] = force.pressing;
    answer["lagMm"] = rounded(force.lagMm, 100);
    answer["holds"] = force.holds;
    answer["capWrites"] = force.capWrites;
    answer["capFailures"] = force.capFailures;
    // The push the force reading estimates (docs/force-reading.md). There is
    // no room for more: the thermal guard's ceiling on the setting is
    // motor.health's capPercent.
    answer["pushNewtons"] = rounded(force.pushNewtons);
}

// motor.health: the drive guard (docs/drive-guard.md). An alarm that stops
// the motor comes with its words, in place of the guard's own figures.
template <typename Status>
void motorHealth(JsonDocument &answer, const Status &health) {
    const auto alarm = drive_guard::describeAlarm(health.alarm);
    answer["available"] = health.available;
    answer["notice"] = drive_guard::noticeId(health.notice);
    answer["temperatureC"] = rounded(health.temperatureC);
    answer["supplyVolts"] = rounded(health.settledVolts);
    answer["alarm"] = health.alarm;
    answer["alarmId"] = alarm.id;
    if (alarm.kind == drive_guard::AlarmKind::Halt) {
        answer["alarmTitle"] = alarm.title;
        answer["alarmMessage"] = alarm.message;
        answer["alarmRecovery"] = alarm.recovery;
        return;
    }
    answer["alarms"] = health.alarms;
    answer["thermal"] = drive_guard::thermalName(health.thermal);
    answer["peakC"] = rounded(health.peakC);
    answer["peakVolts"] = rounded(health.peakVolts);
    answer["maxPeakVolts"] = rounded(health.maxPeakVolts);
    answer["speedShare"] = rounded(health.thermalSpeedShare, 100);
    answer["capPercent"] = health.capPercent;
    answer["supplyTopMmS"] = rounded(health.supplyTopMmS, 1);
    answer["ceilingMmS"] = rounded(health.ceilingMmS, 1);
    answer["accelShare"] = rounded(health.accelShare, 100);
    answer["lowSupply"] = health.lowSupply;
}

// motion.stiffness (docs/stiffness.md).
template <typename Status>
void stiffness(JsonDocument &answer, const Status &st) {
    answer["value"] = st.percent;
    answer["available"] = st.available;
    answer["active"] = st.session;
    answer["pending"] = st.pending;
    answer["waitingForRest"] = st.waitingForRest;
    answer["failed"] = st.failed;
    answer["positionGain"] = st.applied.position;
    answer["speedGain"] = st.applied.speed;
    answer["integralMs"] = st.applied.integral;
    answer["ownPositionGain"] = st.own.position;
    answer["ownSpeedGain"] = st.own.speed;
    answer["ownIntegralMs"] = st.own.integral;
    answer["lagScale"] = rounded(st.lagScale, 100);
}

// motion.pressureHold (docs/pressure-hold.md): its phase, the cap it asks for
// and what the drive holds, the contact.
template <typename Status>
void pressureHold(JsonDocument &answer, const Status &hold) {
    answer["running"] = hold.running;
    answer["phase"] = pressure_hold::phaseName(hold.phase);
    answer["lastRetract"] = pressure_hold::retractName(hold.lastRetract);
    answer["keeper"] = pressure_hold::stallKeeperName(hold.keeper);
    answer["pressure"] = rounded(hold.pressure);
    answer["pastMm"] = rounded(hold.pastMm);
    answer["motion"] = pressure_hold::motionName(hold.motion.motion);
    answer["hz"] = rounded(hold.motion.hz, 100);
    answer["swing"] = rounded(hold.swing);
    if (std::isfinite(hold.capPercent)) answer["capPercent"] = rounded(hold.capPercent);
    answer["capRegister"] = hold.capRegister;
    answer["capKnown"] = hold.capKnown;
    answer["capInForce"] = hold.capInForce;
    if (std::isfinite(hold.contactMm)) answer["contactMm"] = rounded(hold.contactMm, 100);
    answer["force"] = hold.forcePercent;
    answer["halved"] = hold.halved;
    answer["holdMs"] = hold.holdMs;
}

// motion.teach (docs/teach-by-hand.md): the phase, whether the motor is
// disabled, the recording and the taught pattern.
template <typename Status>
void teachByHand(JsonDocument &answer, const Status &t) {
    answer["running"] = t.running;
    answer["phase"] = teach::phaseName(t.phase);
    answer["method"] = teach::methodName(t.method);
    answer["enableOff"] = t.enableOff;
    answer["capKnown"] = t.capKnown;
    answer["stopCause"] = teach::stopCauseName(t.stopCause);
    answer["outcome"] = teach::outcomeName(t.outcome);
    answer["recordedMs"] = t.recordedMs;
    answer["outOfRange"] = t.outOfRange;
    if (std::isfinite(t.measuredMm)) answer["measuredMm"] = rounded(t.measuredMm, 100);
    answer["needsRehome"] = t.needsRehome;
    answer["periodMs"] = t.periodMs;
    answer["depth"] = rounded(t.depthPercent);
    answer["stroke"] = rounded(t.strokePercent);
    answer["rmsMm"] = rounded(t.rmsErrorMm, 100);
    answer["maxMm"] = rounded(t.maxErrorMm, 100);
    answer["savedSlot"] = t.savedSlot;
}

// motion.findDepth (docs/auto-depth.md): the phase, the last touch and the
// depth kept for the next session.
template <typename Status>
void findDepth(JsonDocument &answer, const Status &f) {
    answer["running"] = f.running;
    answer["phase"] = auto_depth::phaseName(f.phase);
    answer["lastAbort"] = auto_depth::abortName(f.lastAbort);
    answer["contactCause"] = pressure_hold::contactCauseName(f.contactCause);
    if (std::isfinite(f.contactMm)) answer["contactMm"] = rounded(f.contactMm, 100);
    answer["marginMm"] = rounded(f.marginMm);
    answer["found"] = std::isfinite(f.depthMm);
    if (std::isfinite(f.depthMm)) answer["depthMm"] = rounded(f.depthMm, 100);
    if (std::isfinite(f.strokeEnginePercent)) answer["strokeEngineDepth"] = rounded(f.strokeEnginePercent);
    if (std::isfinite(f.streamingPercent)) answer["streamingDepth"] = rounded(f.streamingPercent);
    answer["touches"] = f.touches;
}

}  // namespace hat_answers
