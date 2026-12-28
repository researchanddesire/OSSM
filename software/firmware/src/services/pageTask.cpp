#include "pageTask.h"

#include <algorithm>

#include "Strings.h"
#include "components/HeaderBar.h"
#include "constants/Config.h"
#include "ossm/state/ble.h"
#include "ossm/state/settings.h"
#include "services/board.h"
#include "services/display.h"
#include "services/tasks.h"
#include "ui.h"

bool PageTask::create() {
    return xTaskCreatePinnedToCore(run_, name_, stackBytes_, this, 1, handle_, core_) == pdPASS;
}

void PageTask::open() {
    // Claimed here, in the state machine's own thread, so a page drawn after
    // this one always holds a later claim.
    screen_ = claimScreen();
    const bool missing = !create();
    if (missing) speedUnreadSince = screen_.load();
    missing_ = missing;
}

void PageTask::askAgain() {
    const uint32_t screen = screen_;
    // The task ends by itself if its page has been left in the meantime.
    if (!missing_.exchange(false) || !ownsScreen(screen) || create()) return;
    if (!ownsScreen(screen)) return;  // opened again just now, or left
    missing_ = true;
    if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    if (ownsScreen(screen)) {
        showHeaderIcons = false;
        ui::drawTextPage(display.getU8g2(), Tasks::modeStart == mode_start::State::GaveUp
                                                ? ui::pages::modeGaveUpPage
                                                : ui::pages::pageWaitingPage);
        flushDisplay();
    }
    xSemaphoreGive(displayMutex);
}

float PageSpeed::use(float asked, float knob) {
    hint_ = nullptr;
    // Read before the look at the screen: a page that finds no memory claims
    // the screen first, so the page before it never ends that wait.
    uint32_t since = speedUnreadSince;
    if (since == 0) return asked;
    const float speed = settings.speed;
    if (!ownsScreen(screen_)) return std::min(asked, speed);

    // With the knob in charge the app's value is a limit, and another limit
    // asks for no motion. Without it only who spoke last counts.
    const std::optional<float> app = settings.speedBLE;
    const bool appCounts = app.has_value() && (USE_SPEED_KNOB_AS_LIMIT || wasLastSpeedCommandFromBLE());
    const bool knobCounts = !appCounts || USE_SPEED_KNOB_AS_LIMIT;
    bool untouched = false;
    if (since_ != since) {  // this page's first look
        since_ = since;
        waiting_ = app;
        // A knob at rest reads up to 1 % differently.
        untouched = asked <= speed || (speed > 0 && asked < speed + 1);
    }
    const bool anew = (!knobCounts && app != waiting_) ||
                      (knobCounts && knob < Config::Advanced::commandDeadZonePercentage);
    if (untouched || anew) {
        speedUnreadSince.compare_exchange_strong(since, 0);
        return asked;
    }
    hint_ = knobCounts ? ui::strings::speedKnobToZero : ui::strings::speedChange;
    return std::min(asked, speed);
}
