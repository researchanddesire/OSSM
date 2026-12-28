#include "session_reporter.h"

#include <Arduino.h>
#include <esp_log.h>
#include <esp_timer.h>

#include <atomic>
#include <cmath>
#include <memory>
#include <new>

#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "ossm/session_report.h"
#include "ossm/state/settings.h"
#include "ossm/state/state.h"
#include "ossm/state_json.hpp"
#include "services/communication/mqtt.h"
#include "services/motorFeedback.h"
#include "services/motorSafety.h"
#include "services/tasks.h"

// Three parts, so that a slow connection never costs a count: a timer looks at
// the carriage, a task sends what it found, and the control loop of the mode
// says when a play has begun. The task exists only while there is a session
// with the broker, during play and for each last report. Without a connection
// its stack is free, which the next TLS handshake needs.
namespace session_reporter {
namespace {

using session_report::Point;
using session_report::Report;
using session_report::Session;

constexpr uint32_t kLookMs = 10;
// Between two looks while no play is counted and a last report waits.
constexpr uint32_t kWaitMs = 1000;
constexpr uint32_t kDueLookMs = 100;
constexpr uint32_t kRetryMs = 1000;
constexpr uint32_t kConfirmMs = 10000;
// Plays that are over and wait for a connection. One more pushes the oldest
// out. With a HAT and a remote there may be no room for the broker's handshake
// during play: a connection that got lost then comes back in the menu only.
constexpr size_t kMostEnded = 3;

// Held for a few copies at a time, never while allocating or publishing.
portMUX_TYPE sessionMux = portMUX_INITIALIZER_UNLOCKED;
Session *playing = nullptr;       // sessionMux
uint64_t countedRevision = 0;     // sessionMux: the last play that was begun
Session *ended[kMostEnded] = {};  // sessionMux: the oldest first
// sessionMux: pages::timesWithoutOwner() when the plays above were counted.
uint32_t countedFor = 0;
std::atomic<bool> taskRunning{false};
esp_timer_handle_t timer = nullptr;
std::atomic<uint32_t> askedSeconds{0};

bool readPoint(Point &point) {
    point.atMs = millis();
    point.positionMm = getMotorPositionMm();
    point.speed = static_cast<uint8_t>(settings.speed);
    point.stroke = static_cast<uint8_t>(settings.stroke);
    point.sensation = static_cast<uint8_t>(settings.sensation);
    point.depth = static_cast<uint8_t>(settings.depth);
    point.pattern = static_cast<uint8_t>(settings.pattern);
    return std::isfinite(point.positionMm);
}

// False when the timer is running already.
bool lookAgainIn(uint32_t ms) { return esp_timer_start_once(timer, static_cast<uint64_t>(ms) * 1000) == ESP_OK; }

// Takes a play out of the ones that wait. The caller deletes it.
Session *takeLocked(size_t place) {
    Session *taken = ended[place];
    for (size_t n = place; n + 1 < kMostEnded; n++) ended[n] = ended[n + 1];
    ended[kMostEnded - 1] = nullptr;
    return taken;
}

// Before anything is counted or sent: once the dashboard has said that nobody
// owns this OSSM, the plays so far are not for the next owner.
void dropPlaysOfLastOwner() {
    const uint32_t times = pages::timesWithoutOwner();
    Session *dropped[1 + kMostEnded] = {};
    portENTER_CRITICAL(&sessionMux);
    if (countedFor != times) {
        countedFor = times;
        dropped[0] = playing;
        playing = nullptr;
        for (size_t n = 0; n < kMostEnded; n++) dropped[1 + n] = takeLocked(0);
    }
    portEXIT_CRITICAL(&sessionMux);
    for (Session *one : dropped) delete one;
}

// The play that is being counted is over. Returns one that is not reported any
// more: this one, when there is nothing to tell of it, or an older one that had
// to make room.
Session *endLocked() {
    if (playing == nullptr) return nullptr;
    if (playing->empty()) {
        Session *none = playing;
        playing = nullptr;
        return none;
    }
    playing->end();
    Session *pushedOut = ended[kMostEnded - 1] != nullptr ? takeLocked(0) : nullptr;
    size_t place = 0;
    while (ended[place] != nullptr) place++;
    ended[place] = playing;
    playing = nullptr;
    return pushedOut;
}

// The play to report on now. The one that goes on comes first.
const Session *dueLocked(uint32_t now) {
    if (playing != nullptr && playing->due(now)) return playing;
    for (const Session *one : ended) {
        if (one != nullptr && one->due(now)) return one;
    }
    return nullptr;
}

// What to send now. `goesOn`: a play is being counted, so more comes soon.
bool nextReport(Report &report, uint32_t now, bool &goesOn) {
    dropPlaysOfLastOwner();
    portENTER_CRITICAL(&sessionMux);
    const Session *from = dueLocked(now);
    if (from != nullptr) from->take(now, report);
    goesOn = playing != nullptr;
    portEXIT_CRITICAL(&sessionMux);
    return from != nullptr;
}

void reportSent(const Report &report, uint32_t now) {
    Session *done = nullptr;
    portENTER_CRITICAL(&sessionMux);
    if (playing != nullptr && playing->is(report)) playing->sent(report, now);
    for (size_t place = 0; place < kMostEnded; place++) {
        // Its play may have ended while this report was on its way: then the
        // last one is still to come.
        if (ended[place] == nullptr || !ended[place]->is(report)) continue;
        ended[place]->sent(report, now);
        if (ended[place]->done()) done = takeLocked(place);
        break;
    }
    portEXIT_CRITICAL(&sessionMux);
    delete done;
}

// The broker's word that it has the last report, which may be the only one of
// its play: the client forgets what it has not delivered when it is stopped,
// and the next home stops it.
bool delivered(int id) {
    for (uint32_t waited = 0; waited < kConfirmMs && mqttSessionUp(); waited += kDueLookMs) {
        if (mqttDelivered(id)) return true;
        vTaskDelay(pdMS_TO_TICKS(kDueLookMs));
    }
    return false;
}

// The message's id, 0 without one, or -1.
int publish(const Report &report) {
    const Point &newest = report.point[report.points - 1];
    StateJsonInput input = ossm->stateInput();
    input.timestamp = newest.atMs;
    input.position = newest.positionMm;
    input.speed = newest.speed;
    input.stroke = newest.stroke;
    input.sensation = newest.sensation;
    input.depth = newest.depth;
    input.pattern = newest.pattern;
    input.sessionId = report.id;
    // The machine may be in the menu again by now.
    if (!input.state.startsWith("strokeEngine")) input.state = "strokeEngine.idle";
    const String state = buildStateJson(input, /*includePairingCode=*/false);
    const size_t room = state.length() + session_report::kReportRoom;
    const std::unique_ptr<char[]> message(new (std::nothrow) char[room]);
    if (!message) return -1;
    const size_t length = session_report::addToState(message.get(), room, state.c_str(), report);
    if (length == 0) return -1;
    return mqttPublishState(message.get(), length, report.last ? 1 : 0);
}

void reportTask(void *) {
    // A lost session with the broker ends the task: the timer starts it again
    // when there is a new one.
    while (mqttSessionUp() && pages::mayHaveOwner()) {
        Report report;
        bool goesOn = false;
        const uint32_t now = millis();
        if (nextReport(report, now, goesOn)) {
            const int id = publish(report);
            if (id >= 0 && (!report.last || delivered(id))) reportSent(report, now);
            else vTaskDelay(pdMS_TO_TICKS(kRetryMs));
            continue;
        }
        if (!goesOn) break;
        vTaskDelay(pdMS_TO_TICKS(kDueLookMs));
    }
    taskRunning = false;
    vTaskDelete(nullptr);
}

// Internal RAM may not hold the task's stack at the moment. Then it is asked
// again once a second.
bool startTask(uint32_t now) {
    static bool failed = false;
    static uint32_t failedAtMs = 0;
    if (failed && now - failedAtMs < kRetryMs) return false;
    const bool started =
        xTaskCreatePinnedToCore(reportTask, "sessionReport", 5 * configMINIMAL_STACK_SIZE, nullptr,
                                tskIDLE_PRIORITY + 1, nullptr, Tasks::operationTaskCore) == pdPASS;
    if (!started && !failed) ESP_LOGE("SESSION", "Could not create the task that reports the session");
    failed = !started;
    failedAtMs = now;
    return started;
}

// Runs on the esp_timer task, so it must not wait for anything.
void look(void *) {
    portENTER_CRITICAL(&sessionMux);
    const uint64_t revision = countedRevision;
    portEXIT_CRITICAL(&sessionMux);

    Point now;
    const bool readable = readPoint(now);
    // Asked after the position was read: the next mode may count it in another
    // frame, and the way from one to the other is no path.
    const bool over = !motorSafetyEventCurrent(revision);
    dropPlaysOfLastOwner();

    Session *dropped = nullptr;
    bool counting, waiting, wanted;
    portENTER_CRITICAL(&sessionMux);
    if (playing != nullptr && countedRevision == revision) {
        if (over) dropped = endLocked();
        else if (readable) playing->look(now);
    }
    counting = playing != nullptr;
    waiting = ended[0] != nullptr;
    wanted = counting || dueLocked(now.atMs) != nullptr;
    portEXIT_CRITICAL(&sessionMux);

    delete dropped;
    if (wanted && mqttSessionUp() && !taskRunning.exchange(true) && !startTask(now.atMs)) taskRunning = false;
    if (counting) lookAgainIn(kLookMs);
    else if (waiting) lookAgainIn(kWaitMs);
}

}  // namespace

void setSeconds(uint32_t seconds) { askedSeconds = seconds; }

void count(uint64_t revision) {
    // A mode that has been stopped may ask once more on its way out, and the
    // session id may be the next one's by then.
    if (!pages::mayHaveOwner() || !motorSafetyEventCurrent(revision)) return;
    portENTER_CRITICAL(&sessionMux);
    const bool counted = countedRevision == revision;
    portEXIT_CRITICAL(&sessionMux);
    if (counted) return;
    dropPlaysOfLastOwner();

    if (timer == nullptr) {
        esp_timer_create_args_t arguments = {};
        arguments.callback = look;
        arguments.dispatch_method = ESP_TIMER_TASK;
        arguments.name = "sessionCount";
        if (esp_timer_create(&arguments, &timer) != ESP_OK) {
            timer = nullptr;
            return;
        }
    }
    Point point;
    Session *session = readPoint(point) ? new (std::nothrow) Session : nullptr;
    if (session == nullptr) return;
    session->begin(sessionId.c_str(), session_report::intervalMs(askedSeconds.load()), point);

    portENTER_CRITICAL(&sessionMux);
    // The timer has not looked since the last play ended.
    Session *dropped = endLocked();
    playing = session;
    countedRevision = revision;
    portEXIT_CRITICAL(&sessionMux);
    delete dropped;
    // It may be asleep until the last play's report is due again. A look that
    // ends at this moment can send it back to sleep, but only once.
    esp_timer_stop(timer);
    if (!lookAgainIn(kLookMs)) {
        esp_timer_stop(timer);
        lookAgainIn(kLookMs);
    }
}

}  // namespace session_reporter
