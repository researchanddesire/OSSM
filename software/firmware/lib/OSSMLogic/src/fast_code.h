#pragma once

// OSSM_FAST_CODE keeps a function in the ESP32's instruction memory instead of
// flash. It is for code that runs every few milliseconds beside much other
// work: such code is pushed out of the 32 KB flash cache between two runs, and
// reading it back costs about 4 us for every 32 bytes. Put it on the
// definition only.
//
// Instruction memory is small. These functions take 14.5 KB of it and leave
// 3 to 6.5 KB, depending on the image, so measure on hardware before adding
// one. On the ESP32-S3 it is the same memory as the heap; there the code stays
// in flash.
#if defined(ESP_PLATFORM)
#include <esp_attr.h>
#include <sdkconfig.h>
#endif

#if defined(CONFIG_IDF_TARGET_ESP32)
#define OSSM_FAST_CODE IRAM_ATTR
// For a function that calls into a header-only class: what it calls comes
// along. A function defined in a header cannot carry the attribute itself: the
// linker then finds its constants out of reach.
#define OSSM_FAST_CODE_WHOLE IRAM_ATTR __attribute__((noinline, flatten))
#else
#define OSSM_FAST_CODE
#define OSSM_FAST_CODE_WHOLE
#endif
