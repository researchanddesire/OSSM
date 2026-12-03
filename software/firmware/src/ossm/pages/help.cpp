#include "help.h"

#include "components/HeaderBar.h"
#include "services/display.h"
#include "services/radPerf.h"
#include "ui.h"

namespace pages {

void drawHelp() {
    showHeaderIcons = false;

    if (xSemaphoreTake(displayMutex, 100) == pdTRUE) {
        ui::drawTextPage(display.getU8g2(), ui::pages::helpPage);
        {
            // This page sends the whole screen itself: one frame on the
            // Test Rig, timed like refreshPage. Empty in every other build.
            RadPerfDraw frame;
            display.sendBuffer();
        }
        xSemaphoreGive(displayMutex);
    }
}

}  // namespace pages
