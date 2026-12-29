#pragma once

// Settings that nobody keeps.

#include <Arduino.h>

struct Preferences {
    bool begin(const char *, bool) { return true; }
    void end() {}
    size_t putString(const char *, const String &value) { return value.length(); }
    String getString(const char *, const char *otherwise) { return otherwise; }
};
