#pragma once

#include <string>

#include "command/commands.hpp"
#include "ossm/state/ble.h"

// What a legacy text command (set:speed:, go:menu) means for the limit of the
// app that sent it.
inline void noteAppCommand(uint16_t connection, const std::string &command, bool knobInCharge) {
    if (command == "go:menu") appSpeedLimit.stopRequested(connection);
    if (command.rfind("set:speed:", 0) != 0) return;
    // A value the parser refuses changes nothing. It reads as 0 here.
    const auto speed = commandFromString(command.c_str());
    if (speed.command == Commands::setSpeed) appSpeedLimit.set(connection, speed.value, knobInCharge);
}
