#include "help.h"

#include "components/HeaderBar.h"
#include "services/display.h"
#include "ui.h"

namespace pages {

namespace {

void drawHelpPage(const ui::TextPage &page) {
    showHeaderIcons = false;

    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

}  // namespace

void drawHelp() { drawHelpPage(ui::pages::helpPage); }

void drawErrorHelp() { drawHelpPage(ui::pages::errorHelpPage); }

}  // namespace pages
