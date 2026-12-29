#pragma once

// Settings that nobody keeps, except for the drawings on the OSSM.

#include <Arduino.h>

#include "nvs.h"

struct Preferences {
    bool begin(const char *, bool) { return true; }
    void end() {}
    size_t putBytes(const char *key, const void *data, size_t size) {
        savedDrawings[key].assign(static_cast<const char *>(data), size);
        return size;
    }
    size_t putString(const char *, const String &value) { return value.length(); }
    String getString(const char *, const char *otherwise) { return otherwise; }
};
