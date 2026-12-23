#pragma once

#include <cstdint>

// When this OSSM signs in with the dashboard after a start, and when MQTT may
// come up. Pure logic, testable on the native platform; the firmware supplies
// the timer, the readings and the task (src/ossm/pages/pairing.cpp).
//
// One answered sign-in per start is enough. It registers the OSSM, reports
// its version, brings its own broker login and says whether it has an owner;
// that answer is kept in NVS. Nothing asks again until the next start or
// until somebody opens the pairing page.
//
// The order matters: internal RAM cannot hold a sign-in (its task's stack and
// a handshake that peaks near 37 KB) beside the MQTT session. So the sign-in
// goes first, and MQTT comes up when it has ended, or after a while when it
// finds no room. On 1.0.77 MQTT came first: the request started with 16 KB
// free and failed in 15 of 16 starts, and one of them restarted the processor.
namespace sign_in_schedule {

// From the end of the boot homing run to the first look: the task that asks
// for it has ended by then and its stack is free again.
constexpr uint32_t kFirstLookMs = 1000;
// Between two looks while MQTT still waits. A look reads Wi-Fi and the heap
// and allocates nothing.
constexpr uint32_t kLookMs = 2000;
// Between two looks once MQTT is up: a sign-in rarely fits beside it.
constexpr uint32_t kLateLookMs = 60000;
// How long MQTT waits for a sign-in that finds no room, from the moment Wi-Fi
// is up.
constexpr uint32_t kMqttWaitMs = 15000;
// The same for an OSSM that has never had an answer, while a phone is linked:
// somebody is setting it up. The sign-in fits when the phone has left, and
// without it the dashboard doesn't know this OSSM until its next start.
constexpr uint32_t kMqttWaitInSetupMs = 120000;
// After a request that got no answer.
constexpr uint32_t kSetupRetryMs = 5000;
constexpr uint32_t kRetryMs = 60000;
constexpr uint32_t kMaxRetryMs = 3600000;

// Whether asking again would change nothing on this boot. The dashboard's
// refusals (400, 403, 404) stand until somebody acts; no answer at all, a
// timeout, "too many requests" and a fault of the server do not.
inline bool isAnswer(int httpStatus) {
    if (httpStatus == 200) return true;
    return httpStatus >= 400 && httpStatus < 500 && httpStatus != 408 && httpStatus != 429;
}

// What the firmware sees at one look.
struct Look {
    uint32_t nowMs = 0;
    bool wifiUp = false;
    bool busy = false;          // a TLS job, homing, a drawn pattern, MQTT's handshake
    bool fits = false;          // room for the task and its handshake
    bool pageAnswered = false;  // the pairing page has learned the owner on this boot
    bool neverAnswered = false;  // no answer is stored, this is the first one
    bool phoneLinked = false;
};

enum class Action : uint8_t {
    LookAgain,  // after `delayMs`
    SignIn,     // now
    Finish,     // nothing is left to ask on this boot
};

struct Plan {
    Action action = Action::LookAgain;
    uint32_t delayMs = 0;
    bool startMqtt = false;  // true once per boot
};

// Not thread-safe: the armed timer or the running task owns it, never both.
class Schedule {
   public:
    Plan look(const Look &look) {
        Plan plan;
        if (look.pageAnswered) return finish();
        if (!look.wifiUp) {
            // MQTT needs Wi-Fi as well, so it goes on waiting: an OSSM that
            // gets its network later signs in at that moment.
            online_ = false;
            plan.delayMs = betweenLooks();
            return plan;
        }
        if (!online_) {
            online_ = true;
            onlineSinceMs_ = look.nowMs;
        }
        const bool ready = !look.busy && look.fits && due(look.nowMs);
        const uint32_t waitMs =
            look.neverAnswered && look.phoneLinked ? kMqttWaitInSetupMs : kMqttWaitMs;
        const bool overdue = !mqttAsked_ && look.nowMs - onlineSinceMs_ >= waitMs;
        // The first try still goes before an overdue MQTT: the phone that was
        // in its way may have left just now. A second try does not.
        if (ready && !(overdue && failed_)) {
            plan.action = Action::SignIn;
            return plan;
        }
        if (overdue) plan.startMqtt = askForMqtt();
        plan.delayMs = betweenLooks();
        return plan;
    }

    // The task could not be created after all. That counts as a try: MQTT
    // must not wait for ever for a task that never fits.
    Plan notStarted(uint32_t nowMs) {
        failed_ = true;
        notBeforeMs_ = nowMs;
        Plan plan;
        plan.delayMs = betweenLooks();
        return plan;
    }

    // The sign-in has ended.
    Plan ended(bool answered, bool neverAnswered, uint32_t nowMs) {
        if (answered) return finish();
        Plan plan;
        failed_ = true;
        if (neverAnswered && !mqttAsked_) {
            // Being set up: again soon, while there is still room. MQTT's
            // wait runs on.
            notBeforeMs_ = nowMs + kSetupRetryMs;
        } else {
            notBeforeMs_ = nowMs + retryMs_;
            retryMs_ = retryMs_ > kMaxRetryMs / 2 ? kMaxRetryMs : retryMs_ * 2;
            plan.startMqtt = askForMqtt();
        }
        plan.delayMs = betweenLooks();
        return plan;
    }

   private:
    Plan finish() {
        Plan plan;
        plan.action = Action::Finish;
        plan.startMqtt = askForMqtt();
        return plan;
    }

    bool askForMqtt() {
        const bool first = !mqttAsked_;
        mqttAsked_ = true;
        return first;
    }

    uint32_t betweenLooks() const { return mqttAsked_ ? kLateLookMs : kLookMs; }

    bool due(uint32_t nowMs) const {
        return !failed_ || static_cast<int32_t>(nowMs - notBeforeMs_) >= 0;
    }

    bool online_ = false;
    bool mqttAsked_ = false;
    bool failed_ = false;  // a try of this boot has brought no answer
    uint32_t onlineSinceMs_ = 0;
    uint32_t notBeforeMs_ = 0;
    uint32_t retryMs_ = kRetryMs;
};

}  // namespace sign_in_schedule
