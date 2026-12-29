#include "update.h"

#include "NetworkErrorText.h"
#include "components/HeaderBar.h"
#include "constants/Version.h"
#include "ossm/state/network.h"
#include "services/display.h"
#include "services/newVersion.h"
#include "ui.h"

namespace pages {

void drawUpdate() {
    showHeaderIcons = true;

    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::updateCheckingPage);
        endPage();
    }
}

void drawNoUpdate() {
    showHeaderIcons = true;

    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::noUpdatePage);
        endPage();
    }
}

void drawUpdating() {
    showHeaderIcons = true;

    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::updatingPage);
        endPage();
    }
}

void drawUpdateAvailable() {
    showHeaderIcons = true;

    if (beginPage()) {
        ui::TextPage page = ui::pages::updateAvailablePage;
        page.subtitle = networkStatus.targetVersion.c_str();
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

void drawUpdateFailed() {
    showHeaderIcons = true;

    if (beginPage()) {
        ui::TextPage page = networkStatus.error == "update-refused"
                                ? ui::pages::updateRefusedPage
                                : ui::pages::updateFailedPage;
        page.subtitle = ui::networkErrorReason(networkStatus.error.c_str());
        if (networkStatus.error == "low-memory") {
            page.body = ui::strings::updateLowMemoryBody;
        }
        char undone[ui::strings::updateUndoneSize];
        const char *version = newVersion::undone();
        if (networkStatus.error == "update-undone" && version != nullptr) {
            page = ui::pages::updateUndonePage;
            snprintf(undone, sizeof(undone), ui::strings::updateUndoneBody, version, VERSION);
            page.body = undone;
        }
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

}  // namespace pages
