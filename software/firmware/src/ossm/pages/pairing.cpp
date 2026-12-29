#include "pairing.h"

#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>

#include <atomic>
#include <mutex>

#include "FirmwareProvenance.h"
#include "NetworkErrorText.h"
#include "components/HeaderBar.h"
#include "constants/Version.h"
#include "ossm/Events.h"
#include "ossm/OSSM.h"
#include "ossm/pages/wifi.h"
#include "ossm/session_reporter.h"
#include "ossm/state/network.h"
#include "ossm/state/state.h"
#include "ossm/streaming/drawn_pattern.h"
#include "pairing_answers.h"
#include "pairing_logic.h"
#include "services/communication/mqtt.h"
#include "services/communication/pattern_sync.h"
#include "services/communication/rad_ble.h"
#include "services/communication/remote_request.h"
#include "services/deviceIdentity.h"
#include "services/display.h"
#include "services/feedbackTiming.h"
#include "services/flash_rest.h"
#include "services/motorSafety.h"
#include "services/radHil.h"
#include "sign_in_schedule.h"
#include "tls_budget_logic.h"
#include "ui.h"
#include "utils/alloc_watch.h"
#include "utils/firmware_md5.h"
#include "utils/https_client.hpp"
#include "utils/tls_session.hpp"

namespace sml = boost::sml;
using namespace sml;

// Task stacks: the deepest use measured on the Test Rig plus about a quarter.
// The page used up to 5,196 bytes and a sign-in 4,948 with a P-384 certificate
// chain, 3,736 and 3,512 with the dashboard's own (2026-12-24). A chain that
// ends at an elliptic-curve root goes about 520 bytes deeper: with 6,144 bytes
// a sign-in would have had fewer than 700 left. Every byte here is missing for
// the handshake: with 9,216 bytes each, a machine with an OSSM HAT had no room
// for a sign-in and rarely for the page. Both log what they had left.
#ifndef OSSM_PAIRING_PAGE_STACK_BYTES
#define OSSM_PAIRING_PAGE_STACK_BYTES (9 * configMINIMAL_STACK_SIZE)
#endif
#ifndef OSSM_SIGN_IN_STACK_BYTES
#define OSSM_SIGN_IN_STACK_BYTES (9 * configMINIMAL_STACK_SIZE)
#endif

namespace pages {

using pairing_session::Failure;
using pairing_session::Phase;
using pairing_session::Place;
using pairing_session::PollAnswer;
using pairing_session::Session;
using pairing_session::StartAnswer;
using pairing_session::Stored;

static constexpr uint32_t internalRam = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;

// ---------------------------------------------------------------------------
// The owner, as the dashboard last said
// ---------------------------------------------------------------------------

// Kept across restarts (NVS namespace "pairing"), because asking costs a TLS
// handshake that internal RAM can hold only in a short window after a start.
// Every answer to a sign-in or a pairing window updates it. Two or three small
// writes for each code that is shown, none in between.
static pairing_session::OwnerMemory ownerMemory;
// The pairing page has learned on this boot that there is an owner.
static std::atomic<bool> pageAnswered{false};

bool isOssmPaired() { return ownerMemory.stored() == Stored::Paired; }

bool mayHaveOwner() { return ownerMemory.mayHaveOwner(); }

uint32_t timesWithoutOwner() { return ownerMemory.timesFree(); }

// What NVS should hold of it. An answer can come while the OSSM is in a mode:
// the page has been left for one, or a sign-in was on its way when it began.
struct ToStore {
    bool paired = false;
    bool codeOut = false;
    uint8_t reportSeconds = 0;
};
static std::mutex storeLock;
static ToStore toStore;                    // storeLock
static std::atomic<bool> unstored{false};  // something waits, the broker's login included

static void storePairing() {
    std::lock_guard<std::mutex> lock(storeLock);
    Preferences prefs;
    if (!prefs.begin("pairing", false)) return;
    if (!prefs.isKey("paired") || prefs.getBool("paired", false) != toStore.paired) {
        prefs.putBool("paired", toStore.paired);
    }
    if (prefs.getBool("codeOut", false) != toStore.codeOut) prefs.putBool("codeOut", toStore.codeOut);
    if (prefs.getUChar("reportSeconds", 0) != toStore.reportSeconds) {
        prefs.putUChar("reportSeconds", toStore.reportSeconds);
    }
    prefs.end();
}

void storeAtRest() {
    if (!unstored || !restsForFlash() || !unstored.exchange(false)) return;
    storeOfferedLogin();
    storePairing();
}

// `codeOut`: a code can be used that the next start has to know of. A sign-in
// that answers "not paired" settles an older one for the next start: by then it
// has run out.
static void rememberOwner(bool paired, bool codeOut = false) {
    const bool newOwner = ownerMemory.answered(paired);
    networkStatus.isPaired = paired;
    // The dashboard forgot what the slots hold when the last owner unpaired.
    if (newOwner) patternSyncSlotsChanged();
    {
        std::lock_guard<std::mutex> lock(storeLock);
        toStore.paired = paired;
        toStore.codeOut = codeOut;
    }
    unstored = true;
}

// Seconds between two session reports, as the dashboard last answered
// (session_reporter::setSeconds). Kept across restarts for the same reason.
static void rememberReportSeconds(uint8_t seconds) {
    session_reporter::setSeconds(seconds);
    std::lock_guard<std::mutex> lock(storeLock);
    toStore.reportSeconds = seconds;
}

// The dashboard has given this OSSM a code, or says that nobody has used it and
// nobody can any more. Either way there is no owner yet.
static void rememberCode(bool out) {
    ownerMemory.codeIsOut(out);
    rememberOwner(false, out);
    storeAtRest();
}

void loadStoredPairing() {
    Preferences prefs;
    // Read only: this runs while the machine homes, and creating the namespace
    // would write to flash.
    if (!prefs.begin("pairing", true)) return;
    const bool known = prefs.isKey("paired");
    const bool paired = known && prefs.getBool("paired", false);
    const bool codeOut = known && prefs.getBool("codeOut", false);
    const uint8_t reportSeconds = prefs.getUChar("reportSeconds", 0);
    prefs.end();
    rememberReportSeconds(reportSeconds);
    if (!known || !ownerMemory.restore(paired, codeOut)) return;
    ESP_LOGW("PAIRING", "The dashboard's last answer: %s%s", paired ? "paired" : "not paired",
             codeOut ? ", a code was still out" : "");
}

// ---------------------------------------------------------------------------
// Requests to the dashboard
// ---------------------------------------------------------------------------

static HttpsHeaders provenanceHeaders() {
    HttpsHeaders headers;
    headers.emplace_back("X-RAD-Firmware-Provenance-Capability", String("1"));
    const auto token = firmware::provenance::currentToken();
    if (!token.empty()) {
        headers.emplace_back("X-RAD-Firmware-Provenance", String(token.c_str()));
        headers.emplace_back("X-RAD-Firmware-Provenance-ID",
                             String(firmware::provenance::currentTokenId().c_str()));
        headers.emplace_back("X-RAD-Firmware-Image-SHA256",
                             String(firmware::provenance::currentImageSha256().c_str()));
    }
    return headers;
}

// What a sign-in and a new pairing window tell the dashboard, this OSSM's
// secret included (services/deviceIdentity.h). Never log it.
static String deviceReport() {
    JsonDocument doc;
    doc["mac"] = WiFi.macAddress();
    doc["chip"] = String((uint32_t)ESP.getEfuseMac(), HEX);
    doc["md5"] = sketchMd5();
    doc["device"] = "OSSM";
    doc["version"] = VERSION;
    const String secret = deviceSecret();
    if (!secret.isEmpty()) doc["secret"] = secret;
    String body;
    serializeJson(doc, body);
    return body;
}

// A dashboard that knows the secret may answer with a broker login of this
// OSSM's own. MQTT signs in with it from its next start.
static void takeBrokerLogin(JsonVariantConst answer) {
    const JsonObjectConst login = answer["mqtt"].as<JsonObjectConst>();
    if (login.isNull()) return;
    offerBrokerLogin(login["username"] | "", login["password"] | "");
}

// Asked before every new connection of the page. A remote that links while
// the page is open takes RAM that the first handshake still had.
static bool roomForHandshake() {
    const size_t freeBytes = heap_caps_get_free_size(internalRam);
    const size_t largestBlock = heap_caps_get_largest_free_block(internalRam);
    if (tls_budget::check(freeBytes, largestBlock, true, OSSM_TLS_MIN_LARGEST_BLOCK,
                          OSSM_TLS_MIN_FREE_IN_WORKER, OSSM_TLS_MIN_FREE_PAIRING_PAGE) ==
        tls_budget::Verdict::Ok) {
        return true;
    }
    ESP_LOGW("PAIRING", "No room for a handshake: internal free=%u largest=%u, needs %u and %u",
             (unsigned)freeBytes, (unsigned)largestBlock,
             (unsigned)OSSM_TLS_MIN_FREE_PAIRING_PAGE, (unsigned)OSSM_TLS_MIN_LARGEST_BLOCK);
    return false;
}

// ---------------------------------------------------------------------------
// The pairing window
// ---------------------------------------------------------------------------

// What the page shows and Bluetooth reports, and which window the page's task
// works for. The page's task, the state machine and the Bluetooth host all
// come here, so every access is a short copy under the spinlock.
static portMUX_TYPE windowLock = portMUX_INITIALIZER_UNLOCKED;
static Session pairingWindow;
static pairing_session::Worker pairingWorker;
// The newest window's claim on the display (services/display.h).
static uint32_t pairingScreen = 0;
// Internal RAM has no room for the page's task beside a sign-in. A window
// that opens while one runs gets its task when that has ended.
static bool signInRunning = false;
static bool pageAwaitsSignIn = false;

static Session windowSnapshot() {
    portENTER_CRITICAL(&windowLock);
    const Session copy = pairingWindow;
    portEXIT_CRITICAL(&windowLock);
    return copy;
}

// Changes window `number`, unless a newer one has taken its place.
template <typename Change>
static bool changeWindow(uint32_t number, Change change) {
    portENTER_CRITICAL(&windowLock);
    const bool newest = pairingWorker.isNewest(number);
    if (newest) change(pairingWindow);
    portEXIT_CRITICAL(&windowLock);
    return newest;
}

bool isCurrentPairingWindow(uint32_t window) {
    portENTER_CRITICAL(&windowLock);
    const bool newest = pairingWorker.isNewest(window);
    portEXIT_CRITICAL(&windowLock);
    return newest;
}

static bool onPairingPage() {
    return stateMachine != nullptr &&
           (stateMachine->is("pairing"_s) || stateMachine->is("pairing.idle"_s));
}

pairing_session::Place pairingPlace() {
    String state;
    OSSM::writeStateName(state);
    return remote_request::pairingPlace(state.c_str(), bluetoothUpdateRunning());
}

pairing_session::Phase pairingPhase() { return windowSnapshot().phase(); }

String pairingCodeOnScreen() {
    if (!onPairingPage()) return String();
    return String(windowSnapshot().code());
}

void requestPairingCheck() {
    portENTER_CRITICAL(&windowLock);
    pairingWindow.requestCheck();
    portEXIT_CRITICAL(&windowLock);
}

void appendPairingFields(String &info) {
    const Place place = pairingPlace();
    const Session window = windowSnapshot();
    const Phase reported = pairing_session::reportedPhase(place, window.phase());
    char fields[48];
    pairing_session::formatBleFields(fields, sizeof(fields), reported, window, millis());
    info += fields;
}

// For an answer that is awaited although a page that needs its RAM, or nobody
// at all, waits behind it: it is worth a few seconds more, no longer.
class LastCall {
   public:
    bool made() const { return made_; }
    bool goOn(uint32_t nowMs) {
        if (!made_) sinceMs_ = nowMs;
        made_ = true;
        return nowMs - sinceMs_ < pairing_session::kLastPollTimeoutMs;
    }

   private:
    bool made_ = false;
    uint32_t sinceMs_ = 0;
};

// One window, from its first request to its end, on the page's task.
class WindowRun {
   public:
    WindowRun(uint32_t number, uint32_t screen, HttpsJsonClient &https)
        : number_(number), screen_(screen), https_(https) {}

    void run() {
        // Left before its turn came: a sign-in was still running.
        if (!shown()) return;
        openWindow();
        while (shown()) {
            const uint32_t nowMs = millis();
            switch (windowSnapshot().step(nowMs)) {
                case Session::Step::Wait:
                    drawCode(nowMs);
                    vTaskDelay(pdMS_TO_TICKS(kPassMs));
                    break;
                case Session::Step::Poll:
                    askForOwner(pairing_session::kPollTimeoutMs);
                    break;
                case Session::Step::Expire: {
                    // Somebody may have typed the code in its last seconds.
                    const Failure unanswered = askForOwner(pairing_session::kPollTimeoutMs);
                    codeWorks_ = false;
                    changeWindow(number_, [unanswered](Session &window) {
                        window.expire(unanswered);
                    });
                    break;
                }
                case Session::Step::Done:
                    end();
                    return;
            }
        }
        leave();
    }

   private:
    // Between two looks at the page, the countdown and a requested check.
    static constexpr uint32_t kPassMs = 200;

    bool shown() const { return isCurrentPairingWindow(number_) && onPairingPage(); }

    void fail(Failure failure) {
        changeWindow(number_, [failure](Session &window) { window.fail(failure); });
    }

    // The window's first request: it brings a code, or says that this OSSM
    // has an owner already.
    void openWindow() {
        if (WiFi.status() != WL_CONNECTED) return fail(Failure::Wifi);
        // Without a secret the dashboard cannot tell who asks and gives no code.
        if (deviceSecret().isEmpty()) return fail(Failure::Storage);
        const HttpsHeaders headers = provenanceHeaders();
        HttpsRequest request;
        request.url = String(RAD_SERVER) + "/api/ossm/v2/pairing";
        request.body = deviceReport();
        request.headers = &headers;
        request.timeoutMs = pairing_session::kOpenTimeoutMs;
        HttpsAnswer reply;
        const Sent sent = post(request, reply);
        ESP_LOGW("PAIRING", "Pairing window %u: HTTP %d %s", (unsigned)number_, reply.status,
                 reply.error.c_str());
        if (sent == Sent::NoRoom) return fail(Failure::LowMemory);

        JsonDocument body;
        if (sent == Sent::Answered) deserializeJson(body, reply.body);
        const auto start =
            pairing_answers::start(reply.status, body.as<JsonVariantConst>());
        if (start.answer == StartAnswer::AlreadyPaired) learnOwner(body.as<JsonVariantConst>());
        const uint32_t nowMs = millis();
        const bool newest = changeWindow(number_, [&start, nowMs](Session &window) {
            window.onStart(start.answer, start.code, start.expiresInS, nowMs);
        });
        if (start.answer != StartAnswer::Code) return;
        // Left meanwhile: nobody has seen this code. The one before it is
        // worthless either way.
        codeWorks_ = newest && shown();
        rememberCode(codeWorks_);
        if (!codeWorks_) return;
        pairingId_ = start.pairingId;
        code_ = start.code;
        qrUrl_ = String(RAD_SERVER) + "?ossm=" + code_;
    }

    // Asks whether somebody has claimed the code. Returns why there was no
    // answer, None when there was one.
    Failure askForOwner(uint32_t timeoutMs) {
        changeWindow(number_, [](Session &window) { window.pollBegins(); });
        JsonDocument question;
        question["mac"] = WiFi.macAddress();
        question["secret"] = deviceSecret();
        question["pairingId"] = pairingId_;
        HttpsRequest request;
        request.url = String(RAD_SERVER) + "/api/ossm/v2/is-paired";
        serializeJson(question, request.body);
        request.timeoutMs = timeoutMs;
        HttpsAnswer reply;
        JsonDocument body;
        PollAnswer answer = PollAnswer::Error;
        const Sent sent = post(request, reply);
        if (sent == Sent::Answered) {
            deserializeJson(body, reply.body);
            answer = pairing_answers::poll(reply.status, body.as<JsonVariantConst>());
        }
        ESP_LOGI("PAIRING", "Is it paired: HTTP %d %s", reply.status, reply.error.c_str());
        if (answer == PollAnswer::Paired) learnOwner(body.as<JsonVariantConst>());
        if (answer != PollAnswer::Waiting && answer != PollAnswer::RateLimited &&
            answer != PollAnswer::Error) {
            codeWorks_ = false;
            if (answer != PollAnswer::Paired) rememberCode(false);
        }
        const uint32_t nowMs = millis();
        changeWindow(number_, [answer, nowMs](Session &window) { window.onPoll(answer, nowMs); });
        return pairing_session::unansweredBecause(answer, WiFi.status() == WL_CONNECTED,
                                                  sent != Sent::NoRoom);
    }

    void learnOwner(JsonVariantConst answer) {
        takeBrokerLogin(answer);
        rememberOwner(true);
        storeAtRest();
        pageAnswered = true;
    }

    enum class Sent : uint8_t { Answered, Failed, NoRoom };

    // All requests of a window share one connection. When the server has
    // closed it meanwhile, the request goes once more over a new one.
    Sent post(HttpsRequest &request, HttpsAnswer &reply) {
        request.keepWaiting = keepWaiting;
        request.context = this;
        if (https_.connected()) {
            if (https_.post(request, reply)) return Sent::Answered;
            if (!reply.lost || !shown()) return Sent::Failed;
        }
        if (!roomForHandshake()) {
            reply.error = "no room for a handshake";
            return Sent::NoRoom;
        }
        // The handshake can run out of memory after it was let in. Then that is
        // the reason, not the dashboard.
        const uint32_t failedBefore = failedAllocations();
        if (https_.post(request, reply)) return Sent::Answered;
        return failedAllocations() == failedBefore ? Sent::Failed : Sent::NoRoom;
    }

    // Called while an answer is awaited. Keeps the countdown going. MQTT
    // stays paused until the answer to a page that was left is there.
    static bool keepWaiting(void *context) {
        auto &run = *static_cast<WindowRun *>(context);
        const uint32_t nowMs = millis();
        if (!run.shown()) return run.lastCall_.goOn(nowMs);
        run.drawCode(nowMs);
        return true;
    }

    // Somebody has left the page while its code still worked, perhaps because
    // they had just typed it. One last question, unless one was on its way
    // when they left, a newer window waits, or it would take a new handshake.
    void leave() {
        if (!codeWorks_) return;
        if (!lastCall_.made() && https_.connected() && isCurrentPairingWindow(number_)) {
            askForOwner(pairing_session::kLastPollTimeoutMs);
        }
    }

    void end() {
        const Session window = windowSnapshot();
        ESP_LOGW("PAIRING", "Pairing window %u: %s %s", (unsigned)number_,
                 pairing_session::phaseName(window.phase()),
                 pairing_session::failureName(window.failure()));
        stateMachine->process_event(PairingEnded{number_, window.phase() == Phase::Paired});
    }

    // Draws the code once and then, every second, only the time it has left.
    void drawCode(uint32_t nowMs) {
        const Session window = windowSnapshot();
        if (window.phase() != Phase::Code || code_.isEmpty()) return;
        const uint32_t seconds = window.secondsLeft(nowMs);
        if (drawn_ && seconds == secondsShown_) return;
        char clock[12];
        char timeLeft[24];
        pairing_session::formatCountdown(clock, sizeof(clock), seconds);
        snprintf(timeLeft, sizeof(timeLeft), ui::strings::pairingTimeLeft, clock);
        ui::TextPage page = ui::pages::pairingPage;
        page.subtitle = code_.c_str();
        page.qrUrl = qrUrl_.c_str();
        page.bottomText = timeLeft;

        if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(kPassMs)) != pdTRUE) return;
        if (ownsScreen(screen_)) {
            showHeaderIcons = false;
            if (drawn_) {
                ui::drawTextPageBottom(display.getU8g2(), page);
            } else {
                ui::drawTextPage(display.getU8g2(), page);
            }
            flushDisplay();
            drawn_ = true;
            secondsShown_ = seconds;
        }
        xSemaphoreGive(displayMutex);
    }

    const uint32_t number_;
    const uint32_t screen_;
    HttpsJsonClient &https_;
    String pairingId_;
    String code_;
    String qrUrl_;
    // The dashboard still takes the code, as far as this OSSM knows.
    bool codeWorks_ = false;
    LastCall lastCall_;
    bool drawn_ = false;
    uint32_t secondsShown_ = 0;
};

// Works for the newest window until none waits. In a task of its own: a TLS
// handshake needs more stack than the button's task has.
static void runWindows() {
    // First, before any return: it owns the MQTT pause that
    // startPairingTask() took. It lasts as long as the task, so MQTT cannot
    // take the heap between two requests.
    TlsSession tls("pairing", true, OSSM_TLS_MIN_FREE_PAIRING_PAGE);
    HttpsJsonClient https;
    for (;;) {
        portENTER_CRITICAL(&windowLock);
        const uint32_t number = pairingWorker.newest();
        const uint32_t screen = pairingScreen;
        portEXIT_CRITICAL(&windowLock);
        WindowRun(number, screen, https).run();
        // A newer window takes the connection over.
        if (isCurrentPairingWindow(number)) https.close();
        portENTER_CRITICAL(&windowLock);
        const bool another = pairingWorker.goesOnAfter(number);
        portEXIT_CRITICAL(&windowLock);
        if (!another) return;
    }
}

static void pairingTask(void *) {
    // A sign-in or the page before may have ended this moment: the idle task
    // returns their stacks before this one looks at the heap.
    vTaskDelay(pdMS_TO_TICKS(50));
    runWindows();  // its TLS session gives MQTT back here
    ESP_LOGW("PAIRING", "Pairing task: stack left=%u of %u",
             (unsigned)uxTaskGetStackHighWaterMark(nullptr),
             (unsigned)OSSM_PAIRING_PAGE_STACK_BYTES);
    vTaskDelete(nullptr);
}

static void startPairingTask() {
    pauseMqttForTls();  // frees MQTT's TLS buffers so the task's stack fits
    if (xTaskCreatePinnedToCore(pairingTask, "pairingTask", OSSM_PAIRING_PAGE_STACK_BYTES,
                                nullptr, 1, nullptr, 0) == pdPASS) {
        return;
    }
    resumeMqttAfterTls();
    ESP_LOGE("PAIRING", "Could not create the pairing task: internal free=%u largest=%u",
             (unsigned)heap_caps_get_free_size(internalRam),
             (unsigned)heap_caps_get_largest_free_block(internalRam));
    portENTER_CRITICAL(&windowLock);
    pairingWorker.notCreated();
    pairingWindow.fail(Failure::LowMemory);
    const uint32_t number = pairingWorker.newest();
    portEXIT_CRITICAL(&windowLock);
    stateMachine->process_event(PairingEnded{number, false});
}

void checkPairing() {
    noteSetupPageOpened();
    const uint32_t screen = claimScreen();
    networkStatus.clearError();
    networkStatus.clearPairing();
    portENTER_CRITICAL(&windowLock);
    pairingWindow.begin();
    pairingScreen = screen;
    // Not when the task of a window left a moment ago still runs: it goes on
    // with this one.
    const bool needsTask = pairingWorker.open();
    if (needsTask && signInRunning) pageAwaitsSignIn = true;
    const bool startNow = needsTask && !signInRunning;
    portEXIT_CRITICAL(&windowLock);

    if (xSemaphoreTake(displayMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        if (ownsScreen(screen)) {
            showHeaderIcons = false;
            ui::drawTextPage(display.getU8g2(), ui::pages::pairingConnectingPage);
            flushDisplay();
        }
        xSemaphoreGive(displayMutex);
    }

    if (startNow) startPairingTask();
}

static void drawPairingFailed() {
    showHeaderIcons = true;
    if (!beginPage()) return;
    const char *code = networkStatus.error.c_str();
    ui::TextPage page = ui::pages::pairingExpiredPage;
    if (strcmp(code, "expired") != 0) {
        page = ui::pages::pairingFailedPage;
        page.subtitle = ui::networkErrorReason(code);
        page.body = ui::networkErrorHint(code);
    }
    ui::drawTextPage(display.getU8g2(), page);
    endPage();
}

void failPairing() {
    const Session window = windowSnapshot();
    networkStatus.error = pairing_session::networkErrorCode(window.phase(), window.failure());
    drawPairingFailed();
}

void failPairingOffline() {
    portENTER_CRITICAL(&windowLock);
    pairingWindow.begin();
    pairingWindow.fail(Failure::Wifi);
    portEXIT_CRITICAL(&windowLock);
    networkStatus.clearPairing();
    failPairing();
}

void drawPairingSuccess() {
    showHeaderIcons = true;
    if (!beginPage()) return;
    ui::TextPage page = ui::pages::pairingSuccessPage;
    char body[64];
    if (windowSnapshot().alreadyPaired()) {
        page = ui::pages::alreadyPairedPage;
        char id[pairing_logic::SUPPORT_ID_LENGTH + 1];
        pairing_logic::supportId(WiFi.macAddress().c_str(), id);
        if (id[0] != '\0') {
            snprintf(body, sizeof(body), ui::strings::alreadyPairedBody, id);
            page.body = body;
        }
    }
    ui::drawTextPage(display.getU8g2(), page);
    endPage();
}

// ---------------------------------------------------------------------------
// The sign-in after a start
// ---------------------------------------------------------------------------

// When it runs, and when MQTT comes up: lib/OSSMLogic/src/sign_in_schedule.h.
// Owned by the armed timer or by the running task, never by both.
static sign_in_schedule::Schedule signInSchedule;
static esp_timer_handle_t signInTimer = nullptr;

static void followPlan(const sign_in_schedule::Plan &plan) {
    if (plan.startMqtt) requestMqttStart();
    if (plan.action != sign_in_schedule::Action::LookAgain) return;
    if (signInTimer != nullptr &&
        esp_timer_start_once(signInTimer, static_cast<uint64_t>(plan.delayMs) * 1000) == ESP_OK) {
        return;
    }
    ESP_LOGE("PAIRING", "No timer for the sign-in: MQTT starts without it");
    requestMqttStart();
}

static bool pageAtWork() {
    portENTER_CRITICAL(&windowLock);
    const bool atWork = pairingWorker.running();
    portEXIT_CRITICAL(&windowLock);
    return atWork;
}

static bool pageWaits() {
    portENTER_CRITICAL(&windowLock);
    const bool waits = pageAwaitsSignIn;
    portEXIT_CRITICAL(&windowLock);
    return waits;
}

// False when the pairing page has opened since the timer looked.
static bool beginSignIn() {
    portENTER_CRITICAL(&windowLock);
    const bool pageFirst = pairingWorker.running();
    signInRunning = !pageFirst;
    portEXIT_CRITICAL(&windowLock);
    return !pageFirst;
}

static void endSignIn() {
    portENTER_CRITICAL(&windowLock);
    signInRunning = false;
    const bool startPage = pageAwaitsSignIn;
    pageAwaitsSignIn = false;
    portEXIT_CRITICAL(&windowLock);
    if (startPage) startPairingTask();
}

// True when asking again on this boot would change nothing.
static bool signIn() {
    TlsSession budget("sign-in", /*pauseMqtt=*/false);
    if (!budget.ok()) return false;
    const HttpsHeaders headers = provenanceHeaders();
    HttpsRequest request;
    request.url = String(RAD_SERVER) + "/api/ossm/auth";
    request.body = deviceReport();
    request.headers = &headers;
    // A page that opens meanwhile waits for it.
    request.timeoutMs = pairing_session::kOpenTimeoutMs;
    // Gives way to the pairing page and to an update.
    LastCall lastCall;
    request.context = &lastCall;
    request.keepWaiting = [](void *context) {
        if (!mqttPausedForTls() && !pageWaits()) return true;
        return static_cast<LastCall *>(context)->goOn(millis());
    };
    HttpsAnswer reply;
    HttpsJsonClient https;
    const bool answered = https.post(request, reply);
    ESP_LOGW("PAIRING", "Sign-in: HTTP %d %s", reply.status, reply.error.c_str());
    if (!answered) return false;
    if (reply.status == 200) {
        JsonDocument body;
        deserializeJson(body, reply.body);
        const auto answer = pairing_answers::signIn(body.as<JsonVariantConst>());
        if (!answer.understood) return false;
        takeBrokerLogin(body.as<JsonVariantConst>());
        rememberReportSeconds(body["sessionReportSeconds"] | uint8_t{0});
        rememberOwner(answer.isPaired);
        // Before MQTT starts, which uses the login.
        storeAtRest();
    }
    return sign_in_schedule::isAnswer(reply.status);
}

static void signInTask(void *) {
    sign_in_schedule::Plan next;
    next.delayMs = sign_in_schedule::kLookMs;
    if (beginSignIn()) {
        const bool neverAnswered = ownerMemory.stored() == Stored::Unknown;
        const bool answered = signIn();  // its connection and strings are gone now
        ESP_LOGW("PAIRING", "Sign-in task: stack left=%u of %u",
                 (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                 (unsigned)OSSM_SIGN_IN_STACK_BYTES);
        endSignIn();
        next = signInSchedule.ended(answered, neverAnswered, millis());
    }
    radHilTlsJob(false);
    followPlan(next);
    vTaskDelete(nullptr);
}

static void lookForSignIn(void *) {
    const size_t freeBytes = heap_caps_get_free_size(internalRam);
    const size_t largestBlock = heap_caps_get_largest_free_block(internalRam);
    // What the sign-in waits for. A foreground TLS job has paused MQTT and
    // needs the heap itself. A homing run needs its own task stacks: a request
    // that took internal RAM down meanwhile left the second homing pass unable
    // to start (Test Rig, 2026-12-09). MQTT's own handshake is about to take
    // the heap, which the readings above cannot see coming.
    const char *busyWith = pageAtWork()                   ? "the pairing page"
                           : mqttPausedForTls()           ? "another TLS job"
                           : motorHomingSessionActive()   ? "homing"
                           : streaming::drawnPatternBusy() ? "a drawn pattern"
                           : bluetoothUpdateRunning()     ? "an update over Bluetooth"
                           : mqttStartingUp()             ? "MQTT's handshake"
                           // Its own secret goes to flash before it is ever sent.
                           : deviceSecretToMake() && !restsForFlash() ? "the end of a mode"
                                                                      : nullptr;
    sign_in_schedule::Look look;
    look.nowMs = millis();
    look.wifiUp = WiFi.status() == WL_CONNECTED;
    look.busy = busyWith != nullptr;
    look.fits = tls_budget::workerFits(freeBytes, largestBlock, OSSM_SIGN_IN_STACK_BYTES,
                                       OSSM_TLS_MIN_FREE_BACKGROUND);
    look.pageAnswered = pageAnswered.load();
    look.neverAnswered = ownerMemory.stored() == Stored::Unknown;
    look.phoneLinked =
        NimBLEDevice::getServer() != nullptr && NimBLEDevice::getServer()->getConnectedCount() > 0;
    const sign_in_schedule::Plan plan = signInSchedule.look(look);

    if (plan.action == sign_in_schedule::Action::LookAgain) {
        // Said once, not at every look.
        static const char *said = nullptr;
        const char *reason = !look.wifiUp ? "Wi-Fi" : look.busy ? busyWith : "room";
        if (reason != said) {
            said = reason;
            ESP_LOGW("PAIRING",
                     "Sign-in waits for %s: internal free=%u largest=%u, needs %u for its task "
                     "and %u more",
                     reason, (unsigned)freeBytes, (unsigned)largestBlock,
                     (unsigned)OSSM_SIGN_IN_STACK_BYTES, (unsigned)OSSM_TLS_MIN_FREE_BACKGROUND);
        }
    }
    if (plan.action != sign_in_schedule::Action::SignIn) return followPlan(plan);

    feedbackTimingMilestone(feedback_timing::Milestone::PairingRound);
    // The staging observer's internet probe stands aside until the task has
    // released its TLS session.
    radHilTlsJob(true);
    if (xTaskCreatePinnedToCore(signInTask, "signInTask", OSSM_SIGN_IN_STACK_BYTES, nullptr, 1,
                                nullptr, 0) == pdPASS) {
        return;
    }
    radHilTlsJob(false);
    ESP_LOGW("PAIRING", "Could not create the sign-in task: internal free=%u largest=%u",
             (unsigned)freeBytes, (unsigned)largestBlock);
    followPlan(signInSchedule.notStarted(millis()));
}

void startSignIn() {
    if (signInTimer != nullptr) return;  // already scheduled
    // Every entry to the menu clears it, the one after the boot homing too.
    if (isOssmPaired()) networkStatus.isPaired = true;
    // Read here, on the boot task, so the MQTT service never reads NVS.
    loadDeviceIdentity();
    esp_timer_create_args_t timerArgs = {};
    timerArgs.callback = lookForSignIn;
    timerArgs.dispatch_method = ESP_TIMER_TASK;
    timerArgs.name = "signIn";
    if (esp_timer_create(&timerArgs, &signInTimer) != ESP_OK) signInTimer = nullptr;
    sign_in_schedule::Plan first;
    first.delayMs = sign_in_schedule::kFirstLookMs;
    followPlan(first);
}

}  // namespace pages
