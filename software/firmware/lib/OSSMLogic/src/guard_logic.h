#pragma once

// Pure predicate logic extracted from src/ossm/state/guards.cpp.
// No hardware dependencies — testable on native platform.

namespace guard_logic {

/// Check if the speed knob is in a safe position for preflight.
/// guards.cpp lines 18-20 (ossmIsPreflightSafe)
inline bool isPreflightSafeLogic(float potReading,
                                 float deadZonePercentage) {
    return potReading < deadZonePercentage;
}

/// A mode started by a Bluetooth command starts at Bluetooth speed 0 when the
/// controller has told the machine the knob is not the speed limit. The knob
/// then sets nothing, so the start does not wait for it to be turned down.
inline bool startsUnderBluetoothSpeed(bool startedOverBluetooth, bool knobIsSpeedLimit) {
    return startedOverBluetooth && !knobIsSpeedLimit;
}

inline bool isPreflightSafeLogic(float potReading, float deadZonePercentage,
                                 bool startsUnderBluetoothSpeed) {
    return startsUnderBluetoothSpeed || isPreflightSafeLogic(potReading, deadZonePercentage);
}

/// Check if the device is NOT homed.
/// guards.cpp lines 14-15 (ossmIsNotHomed)
inline bool isNotHomedLogic(bool isHomed) { return !isHomed; }

}  // namespace guard_logic
