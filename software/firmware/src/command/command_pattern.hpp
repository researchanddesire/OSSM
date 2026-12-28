#ifndef OSSM_COMMAND_PATTERN_HPP
#define OSSM_COMMAND_PATTERN_HPP

#include <string>

#include "hat_features.h"

// Single source of truth for the BLE command grammar. The NimBLE write
// callback validates against this and the native tests exercise it, so the
// accepted set cannot drift from commandFromString(). It is checked by hand:
// std::regex allocates on every match, and a failed allocation aborts the
// firmware when internal RAM runs low.
//
//   go:(simplePenetration|strokeEngine|streaming|warmUp|menu|restart|update|pairing)
//   go:(pressureHold|teach)     in images that offer them (hat_features.h)
//   set:(speed|stroke|depth|min|max|sensation|buffer|pattern|force):<digits>
//   set:stiffness:<digits>      in images that offer it
//   set:wifi:<ssid without |>|<password>
//   stream:<digits>:<digits>[:now]
namespace ble_command {

inline bool startsWith(const std::string& text, const char* prefix) {
    return text.rfind(prefix, 0) == 0;
}

inline bool isDigits(const std::string& text, size_t from, size_t to) {
    if (from >= to) return false;
    for (size_t i = from; i < to; i++) {
        if (text[i] < '0' || text[i] > '9') return false;
    }
    return true;
}

}  // namespace ble_command

inline bool isValidBleCommand(const std::string& command,
                              const hat_features::Features& features = hat_features::image) {
    using namespace ble_command;
    static const char* const goTargets[] = {
        "simplePenetration", "strokeEngine", "streaming", "menu",
        "restart",           "update",       "pairing",   "warmUp",
        "pressureHold", "teach"};
    static const char* const settings[] = {"speed",     "stroke", "depth",
                                           "min",       "max",
                                           "sensation", "buffer", "pattern",
                                           "force", "stiffness"};

    if (startsWith(command, "go:")) {
        for (const char* target : goTargets) {
            if (command.compare(3, std::string::npos, target) == 0)
                return hat_features::offersMode(target, features);
        }
        return false;
    }
    if (startsWith(command, "stream:")) {
        const size_t colon = command.find(':', 7);
        if (colon == std::string::npos || !isDigits(command, 7, colon)) return false;
        const size_t word = command.find(':', colon + 1);
        return isDigits(command, colon + 1, word == std::string::npos ? command.size() : word) &&
               (word == std::string::npos || command.compare(word, std::string::npos, ":now") == 0);
    }
    if (startsWith(command, "set:wifi:")) {
        const size_t bar = command.find('|', 9);
        return bar != std::string::npos && bar > 9 && bar + 1 < command.size() &&
               command.find_first_of("\r\n", bar + 1) == std::string::npos;
    }
    if (startsWith(command, "set:")) {
        const size_t colon = command.find(':', 4);
        if (colon == std::string::npos ||
            !isDigits(command, colon + 1, command.size())) {
            return false;
        }
        for (const char* setting : settings) {
            if (command.compare(4, colon - 4, setting) == 0)
                return hat_features::offersSetting(setting, features);
        }
    }
    return false;
}

#endif  // OSSM_COMMAND_PATTERN_HPP
