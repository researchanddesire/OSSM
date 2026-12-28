#ifndef OSSM_COMMUNICATION_REMOTE_SURFACE_H
#define OSSM_COMMUNICATION_REMOTE_SURFACE_H

// Which RAD BLE paths this image offers to a Bluetooth client at all.
// remote_request.h decides what the offered ones may do in each state.
//
// A path that isn't offered is left out of the resource list and gets the same
// answer as a path that doesn't exist. Header-only, so the native tests
// (test/test_remote_surface) check what customers get.
namespace remote_surface {

// Bench images: development builds, and the staging builds that the test rigs
// run. Release images and the OSSM ALT's image are neither.
#if defined(RAD_HIL_VARIANT) || defined(VERSIONDEV)
inline constexpr bool kBenchImage = true;
#else
inline constexpr bool kBenchImage = false;
#endif

constexpr bool sameText(const char *a, const char *b) {
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

constexpr bool offersPath(const char *path, bool benchImage = kBenchImage) {
    // The firmware's own results: a page has finished, a step has failed, an
    // update check found nothing. They lead from one page to the next, past
    // whatever that page waits for, so only the page itself may report them.
    if (sameText(path, "event.done") || sameText(path, "event.error") ||
        sameText(path, "event.updateUnavailable"))
        return false;
    // Clears a latched motor fault without a restart. The owner restarts the
    // OSSM instead, which looks at the servo afresh (docs/ossm-hat.md).
    if (sameText(path, "target.guardReset")) return benchImage;
    return true;
}

}  // namespace remote_surface

#endif  // OSSM_COMMUNICATION_REMOTE_SURFACE_H
