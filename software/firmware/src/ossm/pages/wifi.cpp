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
#include "services/setup_join.h"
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

// Which page the setup network's task works for. Pages open on the button's
// task and, for a remote, on a Bluetooth one.
portMUX_TYPE pageTurnsMux = portMUX_INITIALIZER_UNLOCKED;
setup_portal::PageTurns pageTurns;

struct PageTurnsLock {
    PageTurnsLock() { portENTER_CRITICAL(&pageTurnsMux); }
    ~PageTurnsLock() { portEXIT_CRITICAL(&pageTurnsMux); }
};

// The setup network for setup_portal::serve(). Only its task uses WiFiManager.
struct SetupNetwork {
    // A page that asks for the network is on the screen: Wi-Fi Setup, Pairing
    // or Update, opened while the OSSM had no Wi-Fi. Leaving it stops the
    // network.
    bool wanted() {
        {
            PageTurnsLock lock;
            if (!pageTurns.asksForNetwork()) return false;
        }
        return stateMachine->is("wifi"_s) || stateMachine->is("wifi.idle"_s) ||
               stateMachine->is("pairing.wifi"_s) ||
               stateMachine->is("pairing.wifi.idle"_s) ||
               stateMachine->is("update.wifi"_s) ||
               stateMachine->is("update.wifi.idle"_s);
    }

    // On a new network only once that one is stored.
    bool online() {
        return WiFiClass::status() == WL_CONNECTED && !setup_join::running();
    }

    uint32_t page() {
        PageTurnsLock lock;
        return pageTurns.page();
    }

    bool done(uint32_t page) {
        PageTurnsLock lock;
        if (!pageTurns.done(page)) return false;
        // Before the next page can start a task of its own.
        Tasks::wmTaskH = nullptr;
        return true;
    }

    // WiFiManager reports success even when the access point failed to start
    // (it ignores startAP()'s result). Under internal-RAM pressure that would
    // leave the screen asking for "OSSM Setup" with nothing broadcasting.
    void open() {
        wm.setConfigPortalBlocking(false);
        for (int attempt = 0; attempt < setupNetworkAttempts; attempt++) {
            if (attempt > 0) {
                logInternalRam("OSSM Setup network did not start; retrying");
                setup_portal::close(wm);
                vTaskDelay(pdMS_TO_TICKS(500));
            }
            wm.startConfigPortal(ui::strings::ossmSetup);
            if (setupNetworkRunning()) return;
        }
        logInternalRam("OSSM Setup network failed to start");
    }

    setup_portal::Next look() {
        wm.setConfigPortalTimeout(setup_portal::idleLimitSeconds(
            wifiJoinRunning(), WiFi.softAPgetStationNum()));
        wm.process();
        if (setup_join::service())
            stateMachine->process_event(WifiJoinChanged{});

        const auto next = setup_portal::look(wm, online(), setupExitChosen());
        if (next == setup_portal::Next::Stay) vTaskDelay(50);
        return next;
    }

    // The page must not go on asking for a network that is gone.
    void finish(setup_portal::Next next) {
        setup_join::cancel();
        switch (next) {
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
        lookForOwnNetwork();
    }
};

void serviceSetupPortal(void *) {
    SetupNetwork network;
    setup_portal::serve(network);
    benchPortalEnds();
    vTaskDelete(nullptr);
}

// The network opens on its own task: the button doesn't wait for it, and a
// page opened again while the network of the last one closes is taken over.
void startSetupPortal(bool asksForNetwork) {
    bool startTask;
    {
        PageTurnsLock lock;
        startTask = pageTurns.opened(asksForNetwork);
    }
    if (startTask &&
        !Tasks::startOperation(serviceSetupPortal, "wmProcessTask",
                               4 * configMINIMAL_STACK_SIZE, &Tasks::wmTaskH)) {
        PageTurnsLock lock;
        pageTurns.notStarted();
    }
}

const ui::TextPage &joinFailedPage(WifiJoin::Outcome why) {
    switch (why) {
        case WifiJoin::Outcome::WrongPassword:
            return ui::pages::wifiWrongPasswordPage;
        case WifiJoin::Outcome::NotFound:
            return ui::pages::wifiNotFoundPage;
        default:
            return ui::pages::wifiNotJoinedPage;
    }
}

void drawSetupPage(const ui::TextPage &offlinePage) {
    noteSetupPageOpened();
    const bool isConnected = WiFiClass::status() == WL_CONNECTED;
    if (beginPage()) {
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

    startSetupPortal(!isConnected);
}

}  // namespace

void drawWiFi() { drawSetupPage(ui::pages::wifiDisconnectedPage); }

void drawPairingWiFi() { drawSetupPage(ui::pages::pairingWifiPage); }

void drawUpdateWiFi() { drawSetupPage(ui::pages::updateWifiPage); }

void drawWiFiJoin() {
    ui::TextPage page = ui::pages::wifiJoiningPage;
    page.body = setup_join::network();
    if (page.body[0] == '\0') page = joinFailedPage(setup_join::outcome());
    if (beginPage()) {
        showHeaderIcons = true;
        ui::drawTextPage(display.getU8g2(), page);
        endPage();
    }
}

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
