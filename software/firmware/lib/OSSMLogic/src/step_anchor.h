#pragma once

#include <cstdint>
#include <cstdlib>

#include "hat_logic.h"
#include "motor_feedback_logic.h"

// Pure decision for re-anchoring the STEP/DIR pulse count to a HAT's encoder.
// No hardware dependencies — testable on native platform.
//
// The pulse count is where motion believes the shaft is. It drifts when the
// drive misses steps, when an emergency flush omits the command in flight,
// or while another master moves the drive. The encoder measures the shaft,
// but only relative to the home reference recorded in the same telemetry
// continuity epoch, and only a shaft at rest pairs a reading with a count.
namespace step_anchor {

// The encoder count homing recorded at native pulse 0, and its polarity.
struct Reference {
    bool valid = false;
    uint32_t continuity = 0;
    int32_t homeCounts = 0;
    int8_t encoderToNative = 0;
};

struct Inputs {
    Reference reference;
    bool sampleFresh = false;
    uint32_t sampleContinuity = 0;
    int32_t sampleCounts = 0;
    // The encoder stayed within half a step for the settle time.
    bool settled = false;
    bool pulsesIdle = false;
    // False once the count is known to have lost pulses: an emergency flush,
    // or the drive handed back by another master.
    bool countTrusted = true;
    int32_t nativeSteps = 0;
    // Homed travel: native positions run from -travelSteps up to 0.
    int32_t travelSteps = 0;
    int32_t toleranceSteps = 0;
};

enum class Decision : uint8_t {
    Keep,      // the pulse count stands
    Reanchor,  // set the pulse count to the encoder's position
    Rehome,    // neither can be trusted
};

struct Result {
    Decision decision = Decision::Keep;
    int32_t nativeSteps = 0;
};

/// The encoder's position as a native pulse count.
inline int32_t measuredSteps(const Reference &reference, int32_t counts,
                             double countsPerPulse) {
    const auto delta = motor_feedback_logic::encoderDelta(counts, reference.homeCounts);
    return reference.encoderToNative *
           hat_logic::countsToPulses(static_cast<int32_t>(delta), countsPerPulse);
}

inline Result decide(const Inputs &in, double countsPerPulse) {
    const bool encoderUsable = in.reference.valid && in.reference.encoderToNative != 0 &&
        in.sampleFresh && in.sampleContinuity == in.reference.continuity &&
        in.settled && in.pulsesIdle;
    if (encoderUsable) {
        const int32_t measured = measuredSteps(in.reference, in.sampleCounts, countsPerPulse);
        // A position outside the homed travel means the reference no longer
        // describes this shaft.
        const bool insideTravel = measured <= in.toleranceSteps &&
            measured >= -(int64_t{in.travelSteps} + in.toleranceSteps);
        const int64_t drift = int64_t{measured} - in.nativeSteps;
        if (insideTravel) {
            if (!in.countTrusted || std::llabs(drift) > in.toleranceSteps)
                return {Decision::Reanchor, measured};
            return {Decision::Keep, in.nativeSteps};
        }
    }
    return {in.countTrusted ? Decision::Keep : Decision::Rehome, in.nativeSteps};
}

}  // namespace step_anchor
