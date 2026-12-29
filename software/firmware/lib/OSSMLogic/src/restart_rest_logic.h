#ifndef OSSM_RESTART_REST_LOGIC_H
#define OSSM_RESTART_REST_LOGIC_H

#include <cstdint>
#include <cstring>

// Whether the OSSM homes by itself after a start, or rests until somebody
// presses its own button (researchanddesire/rad-app#3831).
//
// A home goes out to the front end stop, the deepest point the machine can
// reach, whatever Depth was set. After a restart that nobody asked for, the
// person may still be in place. No hardware dependencies, so it is tested
// natively (test_restart_rest).
namespace restart_rest {

// The numbers of esp_reset_reason_t (services/restartRest.cpp checks them).
enum Reason : int {
    Unknown = 0,
    PowerOn = 1,  // also a reset through EN: the reset button, a USB tool
    External = 2,
    Software = 3,  // esp_restart()
    Panic = 4,
    InterruptWatchdog = 5,
    TaskWatchdog = 6,
    OtherWatchdog = 7,
    DeepSleep = 8,
    Brownout = 9,
    Sdio = 10,
    Usb = 11,   // a USB tool, on chips with USB of their own
    Jtag = 12,  // a debugger
};

// After an update over Wi-Fi the OSSM homes at once, as it always did.
// `true` makes it rest until its button is pressed.
constexpr bool restsAfterUpdate = false;

struct Start {
    int reason = Unknown;
    // The last run was cut off while a mode was open, or while it rested and
    // its page had not been up for pageForgetsAfterMs (services/restartRest.h).
    bool modeWasOpen = false;
    // The first start of this image: it came by cable or over Wi-Fi.
    bool newImage = false;
};

inline bool rests(const Start &start, bool afterUpdate = restsAfterUpdate) {
    switch (start.reason) {
        // Only the firmware itself does this, and only when asked: Restart in
        // the menu or from a remote, a click on the error page, a new name.
        // With a new image it is the end of an update over Wi-Fi.
        case Software:
            return start.newImage && afterUpdate;
        // Switched on, or reset by a tool on the USB cable. A power cut looks
        // the same: only the open mode tells them apart. Somebody who has just
        // loaded another image by cable is at the machine, not in place.
        case PowerOn:
        case External:
        case Usb:
        case Jtag:
            return start.modeWasOpen && !start.newImage;
        // A crash, a watchdog, a dip in the supply, and whatever the chip
        // can't name.
        default:
            return true;
    }
}

inline bool startsWith(const char *text, const char *prefix) {
    return std::strncmp(text, prefix, std::strlen(prefix)) == 0;
}

// False while a mode may still move the rod, and on the pages that wait for
// the home it left undone. Homing counts: a home asked for in a mode belongs
// to it.
inline bool modeIsOver(const char *state) {
    for (const char *open :
         {"strokeEngine", "simplePenetration", "streaming", "pressureHold", "teach", "findDepth",
          "rampTest", "driveLab", "beltTension", "beltSlipAlert", "menu.beltSlipped",
          "menu.restarted", "homing", "idle"})
        if (startsWith(state, open)) return false;
    return true;
}

// How long the page is up before the rest is forgotten. A plug that
// slips twice within this time still finds it. After it, switching the OSSM
// off and on homes: the way out for an OSSM whose button is broken or missing.
constexpr uint32_t pageForgetsAfterMs = 10000;

}  // namespace restart_rest

#endif  // OSSM_RESTART_REST_LOGIC_H
