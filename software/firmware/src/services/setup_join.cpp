#include "setup_join.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_log.h>
#include <esp_wifi.h>

#include <atomic>
#include <memory>
#include <new>

#include "ossm/OSSM.h"
#include "services/communication/remote_request.h"
#include "services/setup_reply.h"
#include "services/stepper.h"
#include "services/wm.h"

static_assert(
    WifiJoin::kOwnLeaving == WIFI_REASON_ASSOC_LEAVE &&
        WifiJoin::kBadMic == WIFI_REASON_MIC_FAILURE &&
        WifiJoin::kNoHandshake == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT &&
        WifiJoin::kNoNetwork == WIFI_REASON_NO_AP_FOUND &&
        WifiJoin::kLoginFailed == WIFI_REASON_AUTH_FAIL &&
        WifiJoin::kHandshakeTimeout == WIFI_REASON_HANDSHAKE_TIMEOUT,
    "The Wi-Fi driver numbers its reasons in another way");

namespace setup_join {

namespace {

constexpr const char *TAG = "WM";

// Lives until the OSSM is on the network, or has its own one back.
struct Job {
    char name[sizeof(wifi_sta_config_t::ssid) + 1] = {};
    char password[sizeof(wifi_sta_config_t::password) + 1] = {};
    // The OSSM's own network. The driver has the new one in its place, in RAM
    // only, once `replaced` is set.
    wifi_config_t own{};
    bool replaced = false;
    bool storeLater = false;
};

// The network that was saved on the setup page. For that page's task only.
WifiJoin pageJoin;
bool pageHasJob = false;
bool news = false;

// Whoever sets `trying` has the job to itself, until endJob().
std::atomic<bool> trying{false};
std::unique_ptr<Job> job;
// The OSSM is on the new network and still has to store it (storeAtRest()).
// `trying` stays set until then.
std::atomic<bool> unstored{false};

// For other tasks.
std::atomic<bool> dropped{false};
// Why the station is not on that network. The Wi-Fi event task sets it.
std::atomic<uint8_t> lostReason{WifiJoin::kNoReason};

// From here on another task may begin.
void endTrying() {
    // Whatever became of the login: what comes next is stored again.
    esp_wifi_set_storage(WIFI_STORAGE_FLASH);
    trying = false;
}

void endJob() {
    const bool storeLater = job != nullptr && job->storeLater;
    job.reset();
    WiFi.setAutoReconnect(true);
    if (storeLater) {
        unstored = true;
    } else {
        endTrying();
    }
}

void endPageJob() {
    pageHasJob = false;
    endJob();
}

void setJob(const char *name, const char *password) {
    strlcpy(job->name, name, sizeof(job->name));
    strlcpy(job->password, password, sizeof(job->password));
}

// False when the driver takes no login now.
bool login() {
    // It takes a network only while the station is on.
    if (!WiFi.enableSTA(true)) return false;
    if (!job->replaced) {
        if (esp_wifi_get_config(WIFI_IF_STA, &job->own) != ESP_OK ||
            esp_wifi_set_storage(WIFI_STORAGE_RAM) != ESP_OK) {
            return false;
        }
        job->replaced = true;
        // The tries are counted here (WifiJoin), not in the core.
        WiFi.setAutoReconnect(false);
    }
    // Without its login, whose answer is the state after the last one.
    WiFi.begin(job->name, job->password, 0, nullptr, false);
    return esp_wifi_connect() == ESP_OK;
}

// A flash write holds up both cores, so it must not fall into a stroke or a
// home.
bool atRest() {
    String state;
    OSSM::writeStateName(state);
    return !remote_request::isInUse(state.c_str()) &&
           (stepper == nullptr || !stepper->isRunning());
}

// The OSSM is on the new network: from now on it is its own.
bool storeNetwork() {
    wifi_config_t config{};
    if (esp_wifi_get_config(WIFI_IF_STA, &config) != ESP_OK ||
        esp_wifi_set_storage(WIFI_STORAGE_FLASH) != ESP_OK) {
        return false;
    }
    // The driver leaves out the flash when it is given the network it already
    // has in RAM, so one value has to differ. This is the weakest signal that
    // counts, and nothing can be received at either of the two.
    config.sta.threshold.rssi = config.sta.threshold.rssi == -127 ? -126 : -127;
    return esp_wifi_set_config(WIFI_IF_STA, &config) == ESP_OK;
}

void storeNetworkOrSay() {
    if (!storeNetwork()) ESP_LOGE(TAG, "The new Wi-Fi network was not stored");
}

// False while the driver is still busy with the login that has just ended.
bool putOwnNetworkBack() {
    // WiFiManager switches the station off when it opens the setup network,
    // and the driver takes a network only while the station is on.
    return !job->replaced ||
           (WiFi.enableSTA(true) &&
            esp_wifi_set_config(WIFI_IF_STA, &job->own) == ESP_OK);
}

// One step of the login. True once it has ended and the OSSM has a network of
// its own again, the new one or the one from before.
bool step(WifiJoin &join) {
    switch (join.next(WiFi.status() == WL_CONNECTED,
                      lostReason.exchange(WifiJoin::kNoReason), millis())) {
        case WifiJoin::Act::Begin:
            if (!login()) lostReason = WIFI_REASON_UNSPECIFIED;
            break;
        case WifiJoin::Act::Leave:
            WiFi.disconnect();
            break;
        case WifiJoin::Act::Keep:
            if (atRest()) {
                storeNetworkOrSay();
            } else {
                job->storeLater = true;
            }
            return true;
        case WifiJoin::Act::GiveUp:
            ESP_LOGW(TAG, "Could not join the new Wi-Fi network (%d)",
                     static_cast<int>(join.outcome()));
            if (job->replaced) WiFi.disconnect();
            break;
        case WifiJoin::Act::Nothing:
            break;
    }
    return !join.running() && putOwnNetworkBack();
}

setup_portal::Reply reply(bool nothingToJoin) {
    if (pageJoin.running()) {
        return {"Connecting", "This can take half a minute.", job->name};
    }
    if (trying && !pageHasJob) {
        return {"Please Wait",
                "The OSSM is trying a network that came over Bluetooth. Save "
                "yours again in half a minute."};
    }
    if (!nothingToJoin) {
        switch (pageJoin.outcome()) {
            case WifiJoin::Outcome::None:
                break;
            case WifiJoin::Outcome::Joined:
                return {"Connected", "The OSSM is on your Wi-Fi."};
            case WifiJoin::Outcome::WrongPassword:
                return {"Wrong Password",
                        "Check the password and save it again."};
            case WifiJoin::Outcome::NotFound:
                return {"Network Not Found",
                        "Move the OSSM closer to the router, or pick another "
                        "network. The OSSM needs 2.4 GHz Wi-Fi."};
            case WifiJoin::Outcome::NotJoined:
                return {"Can't Connect",
                        "Check the password, or move the OSSM closer to the "
                        "router. The OSSM needs WPA2 or WPA3."};
        }
    }
    return {"No Network", "Pick one, or type its name."};
}

}  // namespace

void begin() {
    WiFi.onEvent(
        [](WiFiEvent_t, WiFiEventInfo_t info) {
            const uint8_t reason = info.wifi_sta_disconnected.reason;
            if (WifiJoin::tells(reason)) lostReason = reason;
        },
        ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
}

bool join(const char *name, const char *password) {
    storeAtRest();
    if (trying.exchange(true)) return false;
    WifiJoin attempt;
    job.reset(new (std::nothrow) Job);
    if (job != nullptr) {
        setJob(name, password);
        attempt.ask(strlen(password), millis());
        // The driver may stay busy for a moment with a login that has failed.
        int waits = 0;
        while (!dropped && !step(attempt) &&
               (attempt.running() || ++waits < 40)) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    endJob();
    return attempt.outcome() == WifiJoin::Outcome::Joined;
}

bool save(const char *name, const char *password) {
    wifi_config_t saved{};
    if (name[0] == '\0' && password[0] != '\0' &&
        esp_wifi_get_config(WIFI_IF_STA, &saved) == ESP_OK) {
        // A new password for the network the form shows. The driver ends a
        // name of full length without a zero.
        saved.sta.password[0] = 0;
        name = reinterpret_cast<const char *>(saved.sta.ssid);
    }
    if (name[0] == '\0') return false;
    if (!pageHasJob) {
        storeAtRest();
        if (trying.exchange(true)) return false;
        pageHasJob = true;
        job.reset(new (std::nothrow) Job);
        if (job == nullptr) {
            endPageJob();
            return false;
        }
    }
    // Another network than a moment ago: that login ends.
    if (pageJoin.running() && job->replaced) WiFi.disconnect();
    setJob(name, password);
    pageJoin.ask(strlen(job->password), millis());
    news = true;
    return true;
}

void storeAtRest() {
    if (!unstored || dropped || !atRest() || !unstored.exchange(false)) return;
    storeNetworkOrSay();
    endTrying();
}

void answerSave() {
    const bool nothingToJoin =
        wm.server->method() == HTTP_POST &&
        !save(wm.server->arg("s").c_str(), wm.server->arg("p").c_str());
    String page;
    page.reserve(1200);
    setup_portal::addReplyPage(page, reply(nothingToJoin));
    wm.server->sendHeader("Cache-Control", "no-store");
    wm.server->send(200, "text/html", page);
}

bool service() {
    if (pageHasJob && !dropped) {
        const bool tried = pageJoin.running();
        const bool ended = step(pageJoin);
        // Once it is on the network, the page closes.
        if (tried && !pageJoin.running() &&
            pageJoin.outcome() != WifiJoin::Outcome::Joined) {
            news = true;
        }
        if (ended) endPageJob();
    }
    const bool told = news;
    news = false;
    return told;
}

void cancel() {
    pageJoin.cancel();
    news = false;
    if (!pageHasJob) return;
    if (job->replaced && !dropped) {
        WiFi.disconnect();
        int waits = 0;
        while (!putOwnNetworkBack() && ++waits < 40) {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    endPageJob();
}

void drop() {
    dropped = true;
    // The task that tries a network may be in the middle of a step.
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_wifi_set_storage(WIFI_STORAGE_FLASH);
}

bool running() { return (trying && !unstored) || dropped; }

const char *network() { return pageJoin.running() ? job->name : ""; }

WifiJoin::Outcome outcome() { return pageJoin.outcome(); }

}  // namespace setup_join
