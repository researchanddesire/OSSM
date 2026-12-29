#pragma once

#include <Arduino.h>

struct Preferences {
    void begin(const char *, bool) {}
    void end() {}
    String getString(const char *, const char *otherwise) { return otherwise; }
    size_t putString(const char *, const String &value) { return value.length(); }
};
