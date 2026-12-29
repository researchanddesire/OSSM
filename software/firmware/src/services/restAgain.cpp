#include "restAgain.h"

#include <esp_attr.h>
#include <esp_system.h>

#include <cstdint>

namespace restAgain {
namespace {
constexpr uint32_t rests = 0x52455354;  // "REST"
RTC_NOINIT_ATTR uint32_t word;
bool afterRest = false;
}  // namespace

void begin() {
    // After a power cut the memory holds anything.
    afterRest = esp_reset_reason() == ESP_RST_SW && word == rests;
    word = 0;
}

bool rested() { return afterRest; }

void rest() { word = rests; }
void homed() { word = 0; }

}  // namespace restAgain
