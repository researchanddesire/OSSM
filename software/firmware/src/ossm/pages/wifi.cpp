#include "wifi.h"

#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_log.h>

#include <atomic>

#include "Strings.h"
#include "ossm/Events.h"
#include "ossm/state/bluetooth.h"
#include "ossm/state/state.h"
#include "components/HeaderBar.h"
#include "services/bench_load.h"
#include "services/display.h"
#include "services/setup_portal.h"
#include "services/tasks.h"
#include "services/wm.h"
#include "ui.h"

namespace sml = boost::sml;
using namespace sml;

namespace pages {

namespace {

constexpr int setupNetworkAttempts = 3;

std::atomic<bool> openedOnDevice{false};

bool setupNetworkRunning() {
    return (WiFi.getMode() & WIFI_MODE_AP) != 0 &&
           WiFi.softAPIP() != IPAddress(0, 0, 0, 0);
}

void logInternalRam(const char *what) {
    ESP_LOGW("WiFi", "%s: internal free=%u largest=%u", what,
             static_cast<unsigned>(
                 heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
             static_cast<unsigned>(heap_caps_get_largest_free_block(
                 MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
}

void serviceSetupPortal(void *) {
    // Every page that shows the setup network: Wi-Fi Setup, and Pairing and
    // Update while the OSSM has no Wi-Fi. Leaving it stops the network.
    auto isInCorrectState = []() {
        return stateMachine->is("wifi"_s) || stateMachine->is("wifi.idle"_s) ||
               stateMachine->is("pairing.wifi"_s) ||
               stateMachine->is("pairing.wifi.idle"_s) ||
               stateMachine->is("update.wifi"_s) ||
               stateMachine->is("update.wifi.idle"_s);
    };

    auto next = setup_portal::Next::Stay;
    while (isInCorrectState()) {
        wm.setConfigPortalTimeout(setup_portal::idleLimitSeconds(
            wifiJoinRunning(), WiFi.softAPgetStationNum()));
        wm.process();

        next = setup_portal::look(wm, WiFiClass::status() == WL_CONNECTED,
                                  setupExitChosen());
        if (next != setup_portal::Next::Stay) break;
        vTaskDelay(50);
    }

    // The page must not go on asking for a network that is gone.
    switch (setup_portal::answer(next, isInCorrectState())) {
        case setup_portal::Next::Online:
            stateMachine->process_event(Done{});
            break;
        case setup_portal::Next::Exit:
            stateMachine->process_event(ReturnToMenu{});
            break;
        case setup_portal::Next::Closed:
            ESP_LOGI("WiFi", "OSSM Setup closed: nobody used it");
            stateMachine->process_event(WifiSetupClosed{});
            break;
        case setup_portal::Next::Stay:
            // The page was left on the OSSM, online or not.
            setup_portal::close(wm);
            break;
    }
    benchPortalEnds();
    Tasks::wmTaskH = nullptr;
    vTaskDelete(nullptr);
}

// WiFiManager reports success even when the access point failed to start
// (it ignores startAP()'s result), and the portal task used to be created
// once with no retry. Under internal-RAM pressure either step could fail and
// leave the screen asking for "OSSM Setup" with nothing broadcasting.
void startSetupPortal() {
    for (int attempt = 0; attempt < setupNetworkAttempts; attempt++) {
        if (attempt > 0) {
            logInternalRam("OSSM Setup network did not start; retrying");
            setup_portal::close(wm);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        wm.startConfigPortal(ui::strings::ossmSetup);
        if (setupNetworkRunning()) break;
    }
    if (!setupNetworkRunning()) {
        logInternalRam("OSSM Setup network failed to start");
    }

    if (!Tasks::startOperation(serviceSetupPortal, "wmProcessTask",
                               4 * configMINIMAL_STACK_SIZE, &Tasks::wmTaskH)) {
        // Without the service task the setup page can never load.
        setup_portal::close(wm);
    }
}

void drawSetupPage(const ui::TextPage &offlinePage) {
    noteSetupPageOpened();
    if (beginPage()) {
        bool isConnected = WiFiClass::status() == WL_CONNECTED;

        if (!isConnected) {
            showHeaderIcons = false;
            ui::drawTextPage(display.getU8g2(), offlinePage);
        } else {
            showHeaderIcons = true;
            ui::drawTextPage(display.getU8g2(),
                             ui::pages::wifiConnectedPage);
        }
        endPage();
    }

    // Only start portal if not already connected
    if (WiFiClass::status() != WL_CONNECTED) {
        wm.setConfigPortalBlocking(false);
        wm.setCleanConnect(true);
        wm.setConnectTimeout(30);
        wm.setConnectRetries(5);
        startSetupPortal();
    }
}

}  // namespace

void drawWiFi() { drawSetupPage(ui::pages::wifiDisconnectedPage); }

void drawPairingWiFi() { drawSetupPage(ui::pages::pairingWifiPage); }

void drawUpdateWiFi() { drawSetupPage(ui::pages::updateWifiPage); }

void drawWiFiClosed() {
    if (beginPage()) {
        showHeaderIcons = true;
        ui::drawTextPage(display.getU8g2(), ui::pages::wifiClosedPage);
        endPage();
    }
}

bool setupPageOpenedOnDevice() { return openedOnDevice; }

void noteSetupPageOpened() {
    // The setup page's own task goes on to the pairing page once the OSSM is
    // online. Whoever opened the first page opened that one too.
    if (Tasks::wmTaskH != nullptr &&
        xTaskGetCurrentTaskHandle() == Tasks::wmTaskH)
        return;
    openedOnDevice = ossmPressedOnDevice();
}

}  // namespace pages
