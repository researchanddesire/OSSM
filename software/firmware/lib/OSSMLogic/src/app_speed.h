#pragma once

// The speed an app sends over Bluetooth, and what is left of it when a mode
// opens. No hardware dependencies: tested natively (test/test_app_speed).

#include <cstdint>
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

/// The limit an app set while the knob is in charge. It outlives the start of
/// a mode, for as long as that app stays connected (rad-app#3770).
///
/// It is kept apart from the speed in use: a fault, or a remote that was
/// lost, sets that one to 0, and no app asked for a limit of 0 then.
class Limit {
  public:
    /// An app on `connection` sent a speed.
    void set(uint16_t connection, float percent, bool knobInCharge) {
        if (!knobInCharge) {
            // A speed, not a limit. Kept, it would move the machine by itself.
            limit_.reset();
            limitBy_ = zeroBy_ = nobody;
        } else if (percent > 0) {
            limit_ = percent;
            limitBy_ = connection;
            zeroBy_ = nobody;
        } else {
            zeroBy_ = connection;
        }
    }

    /// Every way out of a mode ends in the menu. A 0 the mode was open with
    /// paused that mode; kept, it would leave the knob dead in the next one. A 0
    /// sent in the menu stays, also when a page such as Help is opened there.
    void menuOpened() {
        if (modeOpened_) zeroBy_ = nobody;
        modeOpened_ = false;
    }

    /// The app asked for a stop or for the menu, which may be open already. A 0
    /// right before that was part of its Stop, not a limit.
    void stopRequested(uint16_t connection) {
        if (zeroBy_ == connection) zeroBy_ = nobody;
    }

    /// The app's connection ended, and its limit with it.
    void left(uint16_t connection) {
        if (limitBy_ == connection) {
            limit_.reset();
            limitBy_ = nobody;
        }
        if (zeroBy_ == connection) zeroBy_ = nobody;
    }

    /// What a mode that opens now starts with; empty: the knob alone.
    std::optional<float> atModeStart(bool knobInCharge) {
        modeOpened_ = true;
        if (!knobInCharge) return std::nullopt;
        if (zeroBy_ != nobody) return 0.0f;
        return limit_;
    }

  private:
    static constexpr uint16_t nobody = 0xffff;  // motion_link::kNoConnection
    std::optional<float> limit_;
    uint16_t limitBy_ = nobody;
    uint16_t zeroBy_ = nobody;
    bool modeOpened_ = false;
};

}  // namespace app_speed
