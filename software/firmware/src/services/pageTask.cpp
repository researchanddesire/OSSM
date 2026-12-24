#include "pageTask.h"

#include "components/HeaderBar.h"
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
    missing_ = !create();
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
