#pragma once

// NVS for one or more starts of the OSSM: what it holds, and how often it was
// written to.

#include <Arduino.h>

#include <map>
#include <string>

struct Preferences {
    static std::map<std::string, std::string> stored;
    static int writes;

    bool begin(const char *name, bool readOnly) {
        space_ = std::string(name) + "/";
        const auto first = stored.lower_bound(space_);
        const bool known = first != stored.end() && first->first.rfind(space_, 0) == 0;
        // Opened for writing, a new namespace goes to flash at once.
        if (!known && !readOnly) put("", "");
        return known || !readOnly;
    }
    void end() {}

    bool isKey(const char *key) { return stored.count(space_ + key) != 0; }
    size_t putString(const char *key, const char *value) { return put(key, value); }
    size_t getString(const char *key, char *out, size_t size) {
        if (!isKey(key)) return 0;
        return snprintf(out, size, "%s", stored[space_ + key].c_str()) + 1;
    }
    size_t putBool(const char *key, bool value) { return put(key, value ? "1" : "0"); }
    bool getBool(const char *key, bool otherwise) { return isKey(key) ? stored[space_ + key] == "1" : otherwise; }
    size_t putUChar(const char *key, uint8_t value) { return put(key, std::to_string(value)); }
    uint8_t getUChar(const char *key, uint8_t otherwise) {
        return isKey(key) ? std::stoi(stored[space_ + key]) : otherwise;
    }

   private:
    size_t put(const std::string &key, const std::string &value) {
        stored[space_ + key] = value;
        ++writes;
        return value.size();
    }
    std::string space_;
};
