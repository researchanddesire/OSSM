#include "error.h"

#include <atomic>

#include "ossm/state/error.h"
#include "components/HeaderBar.h"
#include "ossm/pages/hello.h"
#include "services/boardSupply.h"
#include "services/display.h"
#include "services/ossmHatMode.h"
#include "services/stepper.h"
#include "ui.h"

namespace pages {

void drawError() {
    stepper->forceStop();
    showHeaderIcons = true;

    // A low supply takes precedence over any other error (Alex, 2026-12-15).
    const bool powerLost = boardSupply::checkNow();
    if (powerLost)
        Serial.printf("BOARD_SUPPLY error shown as power lost volts=%.1f was=\"%s\"\n", boardSupply::volts(),
                      errorState.message.c_str());
    if (beginPage()) {
        ui::TextPage page = ui::pages::errorPage;
        if (powerLost) page.title = ui::strings::lowSupplyTitle;
        page.body = powerLost ? boardSupply::powerLostText() : errorState.message.c_str();
        if (!powerLost && rs485FallbackOffered()) page.bottomText = ui::strings::rs485FallbackPress;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

bool rs485FallbackOffered() {
    return errorState.rs485 && !ossmHatOff() && !boardSupply::low();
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

namespace {
// The screen claim of the Low Power or Power Good page while it is up
// (display.h claimScreen): any other page drawn since takes the screen.
std::atomic<uint32_t> lowPageClaim{0};
std::atomic<uint32_t> goodPageClaim{0};
uint32_t goodShownAtMs = 0;  // header task only
constexpr uint32_t powerGoodShowMs = 2500;

void drawSupplyPage(const char *title, const char *advice, const char *bottom) {
    char body[96];
    snprintf(body, sizeof(body), "Board reads %.1f V. %s", boardSupply::volts(), advice);
    if (beginPage()) {
        ui::TextPage page;
        page.title = title;
        page.body = body;
        page.bottomText = bottom;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}
}  // namespace

void drawLowSupply() {
    showHeaderIcons = false;
    drawSupplyPage(ui::strings::lowSupplyTitle, ui::strings::lowSupplyAdvice,
                   ui::strings::lowSupplyDismiss);
    lowPageClaim.store(claimScreen());
}

void tickSupplyPages(bool freshReading) {
    const uint32_t lowClaim = lowPageClaim.load();
    if (lowClaim != 0 && ownsScreen(lowClaim)) {
        if (!freshReading) return;
        if (boardSupply::warningShown()) {
            // Still low: show the new reading.
            drawSupplyPage(ui::strings::lowSupplyTitle, ui::strings::lowSupplyAdvice,
                           ui::strings::lowSupplyDismiss);
            lowPageClaim.store(claimScreen());
        } else if (!boardSupply::low()) {
            Serial.printf("BOARD_SUPPLY power good shown volts=%.1f\n", boardSupply::volts());
            drawSupplyPage(ui::strings::powerGoodTitle, ui::strings::powerGoodBody, nullptr);
            lowPageClaim.store(0);
            goodPageClaim.store(claimScreen());
            goodShownAtMs = millis();
        }
        return;
    }
    const uint32_t goodClaim = goodPageClaim.load();
    if (goodClaim != 0 && static_cast<uint32_t>(millis() - goodShownAtMs) >= powerGoodShowMs) {
        goodPageClaim.store(0);
        // Back to the homing page, unless homing has moved on to another one.
        if (ownsScreen(goodClaim)) drawHoming();
    }
}

}  // namespace pages
