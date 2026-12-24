#ifndef HAT_FEATURES_H
#define HAT_FEATURES_H

// Which of the OSSM HAT's newer features an image offers.
//
// These features act on a body. A rig or a free rod can't show whether they are
// safe there, so a release image gets each one only after its test list has
// passed with a person at the machine (docs/ossm-hat.md, "Features that wait for
// a test with a person"). Staging and development images have them all.
//
// In an image without a feature it doesn't exist: no menu entry, no line in the
// Bluetooth list, and the same answer as for an unknown word.
//
// Header-only, so the native tests (test/test_hat_features) check what a release
// image and a staging image offer.

namespace hat_features {

struct Features {
    // The setting, its page, `set:stiffness` and `motion.stiffness`. Without it
    // the servo keeps its own gains, whatever another image has stored.
    bool stiffness = false;
    // The page, `go:pressureHold` and `motion.pressureHold`.
    bool pressureHold = false;
    // The page, `go:teach` and `motion.teach`.
    bool teachByHand = false;
    // The page and `motion.findDepth`.
    bool findDepth = false;
    // Warm Up Mode's lead limit slows the pulses (docs/warm-up-lead-limit.md).
    // Without it the lead is only measured, and only for `lead stream`.
    bool leadLimit = false;
    // Where the motor can't hold the Force Limit itself, the motor-side force
    // reading decides where the carriage draws back (docs/force-reading.md).
    // Without it the supply current decides, as before; the gauge shows the
    // motor-side reading either way.
    bool forceReadingDecides = false;
};

// What customers get. One line per feature: turn it to `true` once the
// feature's test list has passed with a person at the machine (and its row in
// test/test_hat_features, which is there so that it never happens by accident).
constexpr Features release() {
    Features offered;
    offered.stiffness = false;
    offered.pressureHold = false;
    offered.teachByHand = false;
    offered.findDepth = false;
    offered.leadLimit = false;
    offered.forceReadingDecides = false;
    return offered;
}

// What staging and development images offer: everything there is to test.
constexpr Features trial() {
    Features offered;
    offered.stiffness = true;
    offered.pressureHold = true;
    offered.teachByHand = true;
    offered.findDepth = true;
    offered.leadLimit = true;
    offered.forceReadingDecides = true;
    return offered;
}

constexpr bool sameText(const char *a, const char *b) {
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

// Only the two tracks named here get the features on trial: an image with any
// other track, or none, counts as a release.
constexpr Features forTrack(const char *track) {
    return sameText(track, "staging") || sameText(track, "development") ? trial() : release();
}

// This image. The OSSM ALT has a single image, on the staging track, and that is
// the one its owners run: it offers what a release offers.
#if defined(FIRMWARE_TRACK) && !defined(OSSM_ALT)
inline constexpr Features image = forTrack(FIRMWARE_TRACK);
#else
inline constexpr Features image = release();
#endif

// False for the RAD BLE path of a feature that is not offered: it is left out of
// the list of resources and answered like a path that doesn't exist.
constexpr bool offersPath(const char *path, const Features &features = image) {
    if (sameText(path, "motion.stiffness")) return features.stiffness;
    if (sameText(path, "motion.pressureHold")) return features.pressureHold;
    if (sameText(path, "motion.teach")) return features.teachByHand;
    if (sameText(path, "motion.findDepth")) return features.findDepth;
    return true;
}

// False for the text command of a feature that is not offered.
constexpr bool offersMode(const char *name, const Features &features = image) {
    if (sameText(name, "pressureHold")) return features.pressureHold;
    if (sameText(name, "teach")) return features.teachByHand;
    return true;
}

constexpr bool offersSetting(const char *name, const Features &features = image) {
    return !sameText(name, "stiffness") || features.stiffness;
}

}  // namespace hat_features

#endif  // HAT_FEATURES_H
