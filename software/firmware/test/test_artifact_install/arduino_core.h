#pragma once

// The little of the ESP32's Arduino core that the update code uses. The String
// of ArduinoFake has no clear() or isEmpty(), and its clock would need a mock,
// so the code under test gets these instead.

#include <Arduino.h>
// ArduinoFake defines these as macros, and the standard library's headers,
// which are included after it, have functions of the same names.
#undef abs
#undef max
#undef min
#undef round

#include <cstdint>
#include <string>

class CoreString {
  public:
    CoreString(const char *text = "") : text_(text) {}
    explicit CoreString(int number) : text_(std::to_string(number)) {}

    const char *c_str() const { return text_.c_str(); }
    unsigned int length() const { return text_.size(); }
    bool isEmpty() const { return text_.empty(); }
    void clear() { text_.clear(); }
    void remove(unsigned int from) { text_.erase(from); }
    bool concat(const char *text, unsigned int size) {
        text_.append(text, size);
        return true;
    }
    bool startsWith(const CoreString &start) const {
        return text_.compare(0, start.text_.size(), start.text_) == 0;
    }
    bool endsWith(const CoreString &end) const {
        return text_.size() >= end.text_.size() &&
               text_.compare(text_.size() - end.text_.size(),
                             std::string::npos, end.text_) == 0;
    }
    CoreString &operator+=(const CoreString &more) {
        text_ += more.text_;
        return *this;
    }
    friend CoreString operator+(CoreString left, const CoreString &right) {
        return left += right;
    }

  private:
    std::string text_;
};

std::uint32_t coreMillis();
void coreDelay(std::uint32_t ms);

#define String CoreString
#define millis coreMillis
#define delay coreDelay
