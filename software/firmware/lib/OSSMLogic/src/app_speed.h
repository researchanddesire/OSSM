#pragma once

// The speed an app sends over Bluetooth. No hardware dependencies: tested
// natively (test/test_pattern_page).

#include <optional>

namespace app_speed {

/// The speed the knob and an app ask for together, in percent.
/// `knobInCharge` is the speed_limit setting: the person holds the knob and
/// the app's value is the most it may ask for. Without it the app's value is
/// the speed itself, until the knob takes the speed back.
inline float asked(float knob, std::optional<float> app, bool knobInCharge, bool appSpokeLast) {
    if (!app.has_value()) return knob;
    if (knobInCharge) return knob * *app / 100;
    return appSpokeLast ? *app : knob;
}

}  // namespace app_speed
