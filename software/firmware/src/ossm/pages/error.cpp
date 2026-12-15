#include "error.h"

#include "ossm/state/error.h"
#include "components/HeaderBar.h"
#include "services/boardSupply.h"
#include "services/display.h"
#include "services/stepper.h"
#include "ui.h"

namespace pages {

void drawError() {
    stepper->forceStop();
    showHeaderIcons = true;

    if (beginPage()) {
        ui::TextPage page = ui::pages::errorPage;
        page.body = errorState.message.c_str();
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

void drawBeltSlipAlert() {
    showHeaderIcons = true;
    if (beginPage()) {
        ui::TextPage page;
        page.title = ui::strings::beltSlipTitle;
        page.body = ui::strings::beltSlipBody;
        page.bottomText = ui::strings::beltSlipPress;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

void drawBeltRehoming() {
    showHeaderIcons = false;
    if (beginPage()) {
        ui::TextPage page;
        page.title = ui::strings::beltRehomeTitle;
        page.body = ui::strings::beltRehomeBody;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

void drawLowSupply() {
    showHeaderIcons = false;
    static char body[96];
    snprintf(body, sizeof(body), "Board reads %.1f V. Plug in the DC supply or use a USB-C PD adapter.",
             boardSupply::volts());
    if (beginPage()) {
        ui::TextPage page;
        page.title = ui::strings::lowSupplyTitle;
        page.body = body;
        page.bottomText = ui::strings::lowSupplyDismiss;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

}  // namespace pages
