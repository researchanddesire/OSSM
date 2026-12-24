#pragma once

// The little of Arduino that the update code uses, for a computer.

#include <strings.h>

#include <cstdint>
#include <string>

class String {
  public:
    String(const char *text = "") : text_(text) {}
    explicit String(int number) : text_(std::to_string(number)) {}

    const char *c_str() const { return text_.c_str(); }
    unsigned int length() const { return text_.size(); }
    bool isEmpty() const { return text_.empty(); }
    void clear() { text_.clear(); }
    void remove(unsigned int from) { text_.erase(from); }
    bool concat(const char *text, unsigned int size) {
        text_.append(text, size);
        return true;
    }
    bool startsWith(const String &start) const {
        return text_.compare(0, start.text_.size(), start.text_) == 0;
    }
    bool endsWith(const String &end) const {
        return text_.size() >= end.text_.size() &&
               text_.compare(text_.size() - end.text_.size(),
                             std::string::npos, end.text_) == 0;
    }
    String &operator+=(const String &more) {
        text_ += more.text_;
        return *this;
    }
    friend String operator+(String left, const String &right) {
        return left += right;
    }

  private:
    std::string text_;
};

std::uint32_t millis();
void delay(std::uint32_t ms);
