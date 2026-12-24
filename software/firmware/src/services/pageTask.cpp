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
    // The task ends by itself if its page has been left in the meantime.
    if (!missing_.exchange(false) || !ownsScreen(screen_) || create()) return;
    missing_ = true;
    if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(100)) != pdTRUE) return;
    if (ownsScreen(screen_)) {
        showHeaderIcons = false;
        ui::drawTextPage(display.getU8g2(), Tasks::modeStart == mode_start::State::GaveUp
                                                ? ui::pages::modeGaveUpPage
                                                : ui::pages::pageWaitingPage);
        flushDisplay();
    }
    xSemaphoreGive(displayMutex);
}
