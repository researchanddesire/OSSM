#pragma once

#include <ArduinoJson.h>
#include <cmath>
#include <cstring>

namespace motion_link {
enum class SpeedWrite { Unhandled, Invalid, Disconnected, Applied };

// The shared server has checked the control lease before this, with one
// exception: a speed of zero on motion.speed is a stop, and every connected
// client may send one (RadBLE's README, "Stopping without the lease").
template<class Apply>
SpeedWrite dispatchLeasedSpeed(const char *path, JsonVariantConst value,
                               uint16_t connection, Apply apply) {
    const bool selectSource = std::strcmp(path, "motion.speed") == 0;
    if (!selectSource && std::strcmp(path, "motion.speedBle") != 0) return SpeedWrite::Unhandled;
    if (!value.is<float>()) return SpeedWrite::Invalid;
    const float speed = value.as<float>();
    // motion.speed takes whole percentages. A stop counts as 0.0 as well.
    if (selectSource && !value.is<int>() && speed != 0) return SpeedWrite::Invalid;
    if (!std::isfinite(speed) || speed < 0 || speed > 100) return SpeedWrite::Invalid;
    return apply(connection, speed, selectSource) ? SpeedWrite::Applied : SpeedWrite::Disconnected;
}
}
