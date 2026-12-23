#pragma once

#include <cmath>

// Motor supply window for decisions based on the AIM drive's measured
// voltage. The drive raises its own alarm on a real undervoltage; this only
// rejects a missing or failing supply. The floor leaves room for a 20 V
// supply that reads or sags slightly below its nominal voltage.
namespace motor_supply {

constexpr float minimumVolts = 18.0f;
constexpr float maximumVolts = 36.0f;

inline bool healthy(float volts) { return volts >= minimumVolts && volts <= maximumVolts; }

// The supply as the controller board reads it itself (services/boardSupply.h).
// Boards from rev 2 on have a 1:40 divider on that pin. Rev 1 has the servo's
// alarm line there, held up to 3.3 V: through the divider's sum that reads as
// more than 100 V, or as nothing while the line is low. Neither is a supply,
// so neither may warn about one.
constexpr float boardReadsFrom = 3.0f;
constexpr float boardReadsTo = 60.0f;

// NAN for a reading that no divider on a supply can give.
inline float boardReading(float volts) {
    return volts >= boardReadsFrom && volts <= boardReadsTo ? volts : NAN;
}

}  // namespace motor_supply
