#include "error.h"

#include <atomic>

#include "ossm/state/error.h"
#include "components/HeaderBar.h"
#include "motor_safety_text.h"
#include "ossm/pages/hello.h"
#include "services/boardSupply.h"
#include "services/display.h"
#include "services/motorSafety.h"
#include "services/ossmHatMode.h"
#include "services/stepper.h"
#include "ui.h"

namespace pages {

namespace {
// Decided when the page is drawn, so that its press does what it says.
std::atomic<bool> offersWithoutHat{false};
}  // namespace

void drawError() {
    stepper->forceStop();
    showHeaderIcons = true;

    // A low supply takes precedence over any other error (Alex, 2026-12-15).
    const bool powerLost = boardSupply::checkNow();
    if (powerLost)
        Serial.printf("BOARD_SUPPLY error shown as power lost volts=%.1f was=\"%s\"\n", boardSupply::volts(),
                      errorState.message.c_str());
    // Not where another master guards the bus: it needs the servo's answers.
    const bool offer = !powerLost && errorState.motorSilent && !ossmHatOff() &&
                       !getMotorSafetyStatus().receiveOnly;
    offersWithoutHat.store(offer);
    if (beginPage()) {
        char text[motor_safety_text::offerTextSize];
        ui::TextPage page = ui::pages::errorPage;
        if (powerLost) {
            page.title = ui::strings::lowSupplyTitle;
            page.body = motor_safety_text::noPower();
        } else if (offer) {
            motor_safety_text::withOffer(errorState.message.c_str(), text, sizeof(text));
            page.body = text;
            page.bottomText = ui::strings::withoutHatBottom;
        } else {
            page.body = errorState.message.c_str();
        }
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

bool withoutHatOffered() { return offersWithoutHat.load(); }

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

void drawBeltSlipped() {
    showHeaderIcons = true;
    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::beltSlippedPage);
        endPage();
    }
}

void drawRestarted() {
    showHeaderIcons = true;
    if (beginPage()) {
        ui::drawTextPage(display.getU8g2(), ui::pages::restartedPage);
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

void drawSupplyPage(const char *title, const char *body, const char *bottom) {
    if (beginPage()) {
        ui::TextPage page;
        page.title = title;
        page.body = body;
        page.bottomText = bottom;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

// With the voltage the board reads now.
void drawLowPage() {
    char body[96];
    snprintf(body, sizeof(body), ui::strings::lowSupplyBody, boardSupply::volts());
    drawSupplyPage(ui::strings::lowSupplyTitle, body, ui::strings::lowSupplyDismiss);
    lowPageClaim.store(claimScreen());
}
}  // namespace

void drawLowSupply() {
    showHeaderIcons = false;
    drawLowPage();
}

void tickSupplyPages(bool freshReading) {
    const uint32_t lowClaim = lowPageClaim.load();
    if (lowClaim != 0 && ownsScreen(lowClaim)) {
        if (!freshReading) return;
        if (boardSupply::warningShown()) {
            // Still low: show the new reading.
            drawLowPage();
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
