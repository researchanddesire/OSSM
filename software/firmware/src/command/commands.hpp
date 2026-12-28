#ifndef OSSM_SOFTWARE_COMMANDS_H
#define OSSM_SOFTWARE_COMMANDS_H

#include <regex>
#include <string>

#include "Arduino.h"
#include "hat_features.h"

// These are BLE commands that we will process and send to the state machine.
// The state machine will execute these commands if appropiate

namespace Prefix {
    const char goTo[] PROGMEM = "go:";
    const char setValue[] PROGMEM = "set:";
}

enum class Commands {
    // GO TO
    goToStrokeEngine,
    goToSimplePenetration,
    goToStreaming,
    goToMenu,
    goToRestart,
    goToUpdate,
    goToPairing,
    goToWarmUp,
    // Constant-pressure hold and grind (needs an OSSM HAT that owns the bus).
    goToPressureHold,
    // Teach by hand (needs an OSSM HAT that owns the bus).
    goToTeach,

    // SET VALUES
    setDepth,
    setSensation,
    setPattern,
    setSpeed,
    setStroke,
    // The nearest and the deepest point of the stroke, 0-100 % of the rail
    // (stroke_points_logic.h), under OSSM-Lite's names for them.
    setMin,
    setMax,
    setWifi,
    setBuffer,
    // Force Limit, 0-100 %; 100 switches it off. Needs an OSSM HAT.
    setForce,
    // Stiffness, 0-100 %; 100 is the drive's own gains. Needs an OSSM HAT
    // that owns the bus (services/stiffness.h).
    setStiffness,

    // STREAMING
    streamPosition,

    ignore
};

struct CommandValue {
    Commands command;
    int value;
    int time;  // Used for streaming commands (time in ms)
    bool now = false;  // A streamed target instead of the running move
};

struct WiFiCredentials {
    String ssid;
    String password;
};

inline CommandValue setCommandValue(const String& str,
                                    const hat_features::Features& features = hat_features::image) {
    // Check if string starts with "set:" and has two colons
    int firstColon = str.indexOf(':');
    int lastColon = str.lastIndexOf(':');
    if (firstColon == -1 || lastColon == -1 || firstColon == lastColon) {
        ESP_LOGI("COMMANDS", "Command not well formed: %s", str.c_str());
        return {Commands::ignore, 0, 0};
    }

    // Get value after last colon and validate it's a number between 0-100
    String command =
        str.substring(4, str.lastIndexOf(':'));  // Skip "set:" and get command
    String valueStr = str.substring(lastColon + 1);
    int value = valueStr.toInt();
    if (value < 0 || value > 100 || valueStr != String(value)) {
        ESP_LOGI("COMMANDS", "Invalid value: %s", str.c_str());
        return {Commands::ignore, 0, 0};
    }

    if (command == "depth") {
        return {Commands::setDepth, value, 0};
    } else if (command == "sensation") {
        return {Commands::setSensation, value, 0};
    } else if (command == "pattern") {
        return {Commands::setPattern, value, 0};
    } else if (command == "speed") {
        return {Commands::setSpeed, value, 0};
    } else if (command == "stroke") {
        return {Commands::setStroke, value, 0};
    } else if (command == "min") {
        return {Commands::setMin, value, 0};
    } else if (command == "max") {
        return {Commands::setMax, value, 0};
    } else if (command == "buffer") {
        return {Commands::setBuffer, value, 0};
    } else if (command == "force") {
        return {Commands::setForce, value, 0};
    } else if (command == "stiffness" && features.stiffness) {
        return {Commands::setStiffness, value, 0};
    } else {
        return {Commands::ignore, 0, 0};
    }
}

// Longest move a stream:<pos>:<time> command may ask for.
constexpr int kMaxStreamTimeMs = 60000;

// 1..maxDigits decimal digits (leading zeros allowed).
inline bool isDecimal(const String& text, unsigned maxDigits) {
    if (text.length() == 0 || text.length() > maxDigits) return false;
    for (unsigned i = 0; i < text.length(); i++) {
        if (text[i] < '0' || text[i] > '9') return false;
    }
    return true;
}

inline CommandValue streamCommandValue(const String& str) {
    // Format: stream:pos:time[:now]
    // pos = 0-100 (position percentage)
    // time = milliseconds to reach position
    // now = instead of the running move and all targets that wait
    const bool now = str.endsWith(":now");
    const int end = str.length() - (now ? 4 : 0);
    int firstColon = str.indexOf(':');
    int lastColon = str.lastIndexOf(':', end - 1);
    if (firstColon == -1 || lastColon == -1 || firstColon == lastColon) {
        ESP_LOGI("COMMANDS", "Stream command not well formed: %s", str.c_str());
        return {Commands::ignore, 0, 0};
    }

    // Extract position (between first and last colon)
    String posStr = str.substring(firstColon + 1, lastColon);
    int pos = posStr.toInt();
    if (!isDecimal(posStr, 3) || pos < 0 || pos > 100) {
        ESP_LOGI("COMMANDS", "Invalid stream position: %s", str.c_str());
        return {Commands::ignore, 0, 0};
    }

    // Extract time (after last colon). The streaming queue keeps it in 16
    // bits, so a longer time used to wrap (70000 ms became 4464 ms); the
    // bound matches RAD BLE motion.position. Digits only, so an overflowing
    // number cannot turn into an arbitrary value either.
    String timeStr = str.substring(lastColon + 1, end);
    int time = timeStr.toInt();
    if (!isDecimal(timeStr, 5) || time < 0 || time > kMaxStreamTimeMs) {
        ESP_LOGI("COMMANDS", "Invalid stream time: %s", str.c_str());
        return {Commands::ignore, 0, 0};
    }

    return {Commands::streamPosition, pos, time, now};
}

static const char test_str[] PROGMEM = "test";

static const char ignore_str[] PROGMEM = "ignore";

inline WiFiCredentials parseWiFiCommand(const String& str) {
    // Expected format: set:wifi:<ssid>|<password>
    if (!str.startsWith("set:wifi:")) {
        return {"", ""};
    }

    String credentials = str.substring(9);  // Skip "set:wifi:"
    int pipeIndex = credentials.indexOf('|');

    if (pipeIndex == -1) {
        return {"", ""};
    }

    String ssid = credentials.substring(0, pipeIndex);
    String password = credentials.substring(pipeIndex + 1);

    return {ssid, password};
}

inline CommandValue commandFromString(const String& str,
                                      const hat_features::Features& features = hat_features::image) {
    if (str.startsWith("go:")) {
        if (str == "go:strokeEngine") return {Commands::goToStrokeEngine, 0, 0};
        if (str == "go:simplePenetration")
            return {Commands::goToSimplePenetration, 0, 0};
        if (str == "go:streaming") return {Commands::goToStreaming, 0, 0};
        if (str == "go:menu") return {Commands::goToMenu, 0, 0};
        if (str == "go:restart") return {Commands::goToRestart, 0, 0};
        if (str == "go:update") return {Commands::goToUpdate, 0, 0};
        if (str == "go:pairing") return {Commands::goToPairing, 0, 0};
        if (str == "go:warmUp") return {Commands::goToWarmUp, 0, 0};
        // isValidBleCommand has turned away a mode this image doesn't offer;
        // here it changes nothing, instead of leaving for the menu.
        if (str == "go:pressureHold")
            return {features.pressureHold ? Commands::goToPressureHold : Commands::ignore, 0, 0};
        if (str == "go:teach") return {features.teachByHand ? Commands::goToTeach : Commands::ignore, 0, 0};
        return {Commands::goToMenu, 0, 0};  // Default
    }

    if (str.startsWith("set:wifi:")) {
        return {Commands::setWifi, 0, 0};
    }

    if (str.startsWith("set:")) {
        return setCommandValue(str, features);
    }

    if (str.startsWith("stream:")) {
        return streamCommandValue(str);
    }

    return {Commands::ignore, 0, 0};
}

#endif  // OSSM_SOFTWARE_COMMANDS_H
