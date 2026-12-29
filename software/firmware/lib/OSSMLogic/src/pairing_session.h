#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "pairing_logic.h"

// The pairing window: the one place where this OSSM asks the dashboard to be
// linked to an account. Pure logic, testable on the native platform; the
// firmware supplies the HTTPS calls, the display, the stored answer and the
// locking (src/ossm/pages/pairing.cpp). How it all fits together is described
// in docs/pairing.md.
//
// A window opens with POST /api/ossm/v2/pairing, which answers with a short
// code that works for a few minutes. The OSSM shows it (screen, QR code and
// the Bluetooth pairing characteristic) and asks /api/ossm/v2/is-paired every
// few seconds, or at once when an app says it has claimed the code, until the
// code is claimed, expires or is replaced. Nothing runs outside a window.
namespace pairing_session {

// One question every 5 s: the page answers a person who has just typed the
// code. All of them share one HTTPS connection, so a question costs no
// handshake.
constexpr uint32_t kPollIntervalMs = 5000;
// The first request makes the connection and may meet a server that has to
// start first; the questions after it need neither.
constexpr uint32_t kOpenTimeoutMs = 15000;
constexpr uint32_t kPollTimeoutMs = 10000;
// The last question, asked when somebody has left the page: short, because
// MQTT stays paused until it is answered.
constexpr uint32_t kLastPollTimeoutMs = 4000;
constexpr uint32_t kRateLimitedRetryMs = 30000;
// The dashboard says how long the code works. 5 minutes when it does not.
constexpr uint32_t kDefaultWindowS = 300;
constexpr uint32_t kMaxWindowS = 900;
constexpr size_t kCodeCapacity = pairing_logic::MAX_PAIRING_CODE_LENGTH + 1;
// The dashboard's name for one window, a UUID: 36 characters.
constexpr size_t kPairingIdCapacity = 40;

enum class Phase : uint8_t { Idle, Busy, Connecting, Code, Paired, Failed, Expired };

enum class Failure : uint8_t {
    None,
    Wifi,
    Server,
    LowMemory,
    RateLimited,
    Replaced,
    Refused,
    Storage,  // this OSSM cannot keep the secret that the dashboard knows it by
};

inline const char *phaseName(Phase phase) {
    switch (phase) {
        case Phase::Idle: return "idle";
        case Phase::Busy: return "busy";
        case Phase::Connecting: return "connecting";
        case Phase::Code: return "code";
        case Phase::Paired: return "paired";
        case Phase::Failed: return "failed";
        case Phase::Expired: return "expired";
    }
    return "idle";
}

// The reason in the Bluetooth `detail` field of a failed window.
inline const char *failureName(Failure failure) {
    switch (failure) {
        case Failure::Wifi: return "wifi";
        case Failure::Server: return "server";
        case Failure::LowMemory: return "low-memory";
        case Failure::RateLimited: return "rate-limited";
        case Failure::Replaced: return "replaced";
        case Failure::Refused: return "refused";
        case Failure::Storage: return "storage";
        case Failure::None: break;
    }
    return "";
}

// NetworkStatus::error for the screen and the Bluetooth state. A RADR already
// has a text for "wifi", "low-memory" and "pairing-failed".
inline const char *networkErrorCode(Phase phase, Failure failure) {
    if (phase == Phase::Expired) return "expired";
    switch (failure) {
        case Failure::Wifi: return "wifi";
        case Failure::LowMemory: return "low-memory";
        case Failure::RateLimited: return "rate-limited";
        case Failure::Replaced: return "replaced";
        case Failure::Refused: return "refused";
        case Failure::Storage: return "storage";
        case Failure::Server:
        case Failure::None: break;
    }
    return "pairing-failed";
}

// Where the machine is, as far as pairing cares. Which state is which:
// remote_request::pairingPlace().
enum class Place : uint8_t {
    Free,    // the menu or an information page: a window can open
    Window,  // a pairing window is on the screen
    Busy,    // homing, playing, updating or on the error page
};

// The phase reported over Bluetooth: the window's own while one is on the
// screen, otherwise whether one could open.
inline Phase reportedPhase(Place place, Phase phase) {
    switch (place) {
        case Place::Window: return phase == Phase::Idle ? Phase::Connecting : phase;
        case Place::Free: return Phase::Idle;
        case Place::Busy: break;
    }
    return Phase::Busy;
}

// What a request to pair from an app or a remote does. It never interrupts a
// play mode: there it is refused, and whoever asked is told that the machine
// is busy.
enum class OpenAction : uint8_t {
    Open,         // leave the page on the screen, if any, and open a window
    AlreadyOpen,  // a window has its code, or is getting it: leave it alone
    RefuseBusy,
};

inline OpenAction decideOpen(Place place, Phase phase) {
    switch (place) {
        case Place::Free: return OpenAction::Open;
        case Place::Window:
            // A window that has ended stays on the screen until somebody
            // presses. "Paired" is asked again too: the owner may have
            // unpaired this OSSM on the dashboard since.
            return phase == Phase::Paired || phase == Phase::Failed || phase == Phase::Expired
                       ? OpenAction::Open
                       : OpenAction::AlreadyOpen;
        case Place::Busy: break;
    }
    return OpenAction::RefuseBusy;
}

// One-letter writes on the pairing characteristic.
enum class BleRequest : uint8_t { None, Open, Check, Leave };

inline BleRequest parseBleRequest(const char *value, size_t length) {
    if (value == nullptr || length != 1) return BleRequest::None;
    switch (value[0]) {
        case 'P': return BleRequest::Open;
        case 'C': return BleRequest::Check;
        case 'X': return BleRequest::Leave;
        default: return BleRequest::None;
    }
}

enum class StartAnswer : uint8_t { Code, AlreadyPaired, RateLimited, Refused, Error };
enum class PollAnswer : uint8_t { Paired, Waiting, Expired, Replaced, Refused, RateLimited, Error };

inline bool statusIs(const char *status, const char *expected) {
    return status != nullptr && strcmp(status, expected) == 0;
}

// POST /api/ossm/v2/pairing: 200 {isPaired, pairingId, code, expiresIn}, 403
// {status: "refused"} when the dashboard knows this OSSM by another secret.
// `isPaired` is read first: an OSSM that has an owner gets no code.
inline StartAnswer startAnswerFrom(int httpStatus, const char *status, bool isPaired,
                                   const char *code, const char *pairingId) {
    if (httpStatus == 429) return StartAnswer::RateLimited;
    if (httpStatus == 403 && statusIs(status, "refused")) return StartAnswer::Refused;
    if (httpStatus != 200) return StartAnswer::Error;
    if (isPaired) return StartAnswer::AlreadyPaired;
    if (!pairing_logic::isValidPairingCode(code)) return StartAnswer::Error;
    if (pairingId == nullptr || pairingId[0] == '\0' ||
        strlen(pairingId) >= kPairingIdCapacity) {
        return StartAnswer::Error;
    }
    return StartAnswer::Code;
}

// POST /api/ossm/v2/is-paired. Only the route's own answers count, each with
// its `status`: a page from anything in between (a proxy, a login page, a
// deployment that is gone, which answers 410) is a failed question and is
// asked again. 404 {"unknown"} says that the dashboard has no such OSSM any
// more, so its code is worth nothing.
inline PollAnswer pollAnswerFrom(int httpStatus, const char *status) {
    switch (httpStatus) {
        case 200: return statusIs(status, "paired") ? PollAnswer::Paired : PollAnswer::Error;
        case 403: return statusIs(status, "refused") ? PollAnswer::Refused : PollAnswer::Error;
        case 404: return statusIs(status, "unknown") ? PollAnswer::Expired : PollAnswer::Error;
        case 410:
            if (statusIs(status, "replaced")) return PollAnswer::Replaced;
            return statusIs(status, "expired") ? PollAnswer::Expired : PollAnswer::Error;
        case 418: return statusIs(status, "waiting") ? PollAnswer::Waiting : PollAnswer::Error;
        case 429: return PollAnswer::RateLimited;
        default: return PollAnswer::Error;
    }
}

// Why the last question about a code brought nothing, None when it did. The
// page must not say that nobody used the code when nobody can know.
inline Failure unansweredBecause(PollAnswer answer, bool wifiUp, bool hadRoom) {
    if (answer == PollAnswer::RateLimited) return Failure::RateLimited;
    if (answer != PollAnswer::Error) return Failure::None;
    if (!wifiUp) return Failure::Wifi;
    return hadRoom ? Failure::Server : Failure::LowMemory;
}

// What the dashboard last said about this OSSM's owner.
enum class Stored : uint8_t { Unknown, Paired, Unpaired };

// What this OSSM knows about its owner: the dashboard's last answer, and
// whether somebody may have used a code since. The firmware keeps both across
// restarts. Several tasks read it.
class OwnerMemory {
   public:
    Stored stored() const { return stored_.load(); }

    // What was kept from before the restart. False when this start has brought
    // an answer already.
    bool restore(bool paired, bool codeOut) {
        Stored unknown = Stored::Unknown;
        if (!stored_.compare_exchange_strong(unknown,
                                             paired ? Stored::Paired : Stored::Unpaired)) {
            return false;
        }
        codeOut_ = codeOut && !paired;
        return true;
    }

    // The dashboard's answer to a sign-in or a window. True when it brings an
    // owner that this OSSM did not know of. "Not paired" does not settle a
    // code that is out: it works until it runs out.
    bool answered(bool paired) {
        const Stored before = stored_.exchange(paired ? Stored::Paired : Stored::Unpaired);
        if (paired) codeOut_ = false;
        else ++timesFree_;
        return paired && before != Stored::Paired;
    }

    // From the moment a code is shown somebody can use it, and the OSSM hears
    // of it only when it asks: the page may be left, the last question may get
    // no answer, or the power may go off first. It is over when the dashboard
    // says that nobody has used the code and nobody can any more.
    void codeIsOut(bool out) { codeOut_ = out; }

    // Whether Stroke Engine should send the dashboard what the machine does.
    // Only a clear "not paired" keeps it quiet, because the dashboard drops
    // what an OSSM without an owner sends, and whatever is not sent is lost
    // for the owner.
    bool mayHaveOwner() const { return stored() != Stored::Unpaired || codeOut_.load(); }

    // How often the dashboard has said "not paired" since the start. What was
    // counted before such an answer is the last owner's, and the next one must
    // never get it, also when a code that is out brings them a moment later.
    uint32_t timesFree() const { return timesFree_.load(); }

   private:
    std::atomic<Stored> stored_{Stored::Unknown};
    std::atomic<bool> codeOut_{false};
    std::atomic<uint32_t> timesFree_{0};
};

// One pairing window. Not thread-safe: the firmware guards it with a
// spinlock, so its methods make no library calls.
class Session {
   public:
    enum class Step : uint8_t { Wait, Poll, Expire, Done };

    void begin() {
        phase_ = Phase::Connecting;
        failure_ = Failure::None;
        code_[0] = '\0';
        alreadyPaired_ = false;
        checkRequested_ = false;
    }

    void fail(Failure failure) {
        phase_ = Phase::Failed;
        failure_ = failure;
        code_[0] = '\0';
        checkRequested_ = false;
    }

    void onStart(StartAnswer answer, const char *code, uint32_t expiresInS, uint32_t nowMs) {
        if (phase_ != Phase::Connecting) return;
        switch (answer) {
            case StartAnswer::Code: {
                // A plain copy, because the firmware calls this under a spinlock.
                size_t i = 0;
                for (; code != nullptr && code[i] != '\0' && i + 1 < sizeof(code_); ++i) {
                    code_[i] = code[i];
                }
                code_[i] = '\0';
                uint32_t windowS = expiresInS == 0 ? kDefaultWindowS : expiresInS;
                if (windowS > kMaxWindowS) windowS = kMaxWindowS;
                expiresAtMs_ = nowMs + windowS * 1000;
                nextPollAtMs_ = nowMs + kPollIntervalMs;
                phase_ = Phase::Code;
                return;
            }
            case StartAnswer::AlreadyPaired:
                phase_ = Phase::Paired;
                alreadyPaired_ = true;
                return;
            case StartAnswer::RateLimited: fail(Failure::RateLimited); return;
            case StartAnswer::Refused: fail(Failure::Refused); return;
            case StartAnswer::Error: fail(Failure::Server); return;
        }
    }

    Step step(uint32_t nowMs) const {
        if (phase_ != Phase::Code) return Step::Done;
        if (reached(nowMs, expiresAtMs_)) return Step::Expire;
        if (checkRequested_ || reached(nowMs, nextPollAtMs_)) return Step::Poll;
        return Step::Wait;
    }

    // An app has claimed the code: ask the dashboard now instead of waiting.
    bool requestCheck() {
        if (phase_ != Phase::Code) return false;
        checkRequested_ = true;
        return true;
    }

    // A question is about to be asked. A check requested while it is on its
    // way counts for the next one: the answer may be from before the claim.
    void pollBegins() { checkRequested_ = false; }

    void onPoll(PollAnswer answer, uint32_t nowMs) {
        if (phase_ != Phase::Code) return;
        switch (answer) {
            case PollAnswer::Paired:
                phase_ = Phase::Paired;
                code_[0] = '\0';
                checkRequested_ = false;
                return;
            case PollAnswer::Waiting:
            case PollAnswer::Error:
                nextPollAtMs_ = nowMs + kPollIntervalMs;
                return;
            case PollAnswer::RateLimited:
                nextPollAtMs_ = nowMs + kRateLimitedRetryMs;
                checkRequested_ = false;
                return;
            case PollAnswer::Expired: expire(); return;
            case PollAnswer::Replaced: fail(Failure::Replaced); return;
            case PollAnswer::Refused: fail(Failure::Refused); return;
        }
    }

    // The code has run out. `unanswered`: why the last question about it
    // brought nothing (unansweredBecause).
    void expire(Failure unanswered = Failure::None) {
        if (phase_ != Phase::Code) return;
        if (unanswered != Failure::None) return fail(unanswered);
        phase_ = Phase::Expired;
        code_[0] = '\0';
        checkRequested_ = false;
    }

    // Whole seconds left on the code, rounded up; 0 without a code.
    uint32_t secondsLeft(uint32_t nowMs) const {
        if (phase_ != Phase::Code || reached(nowMs, expiresAtMs_)) return 0;
        return (expiresAtMs_ - nowMs + 999) / 1000;
    }

    Phase phase() const { return phase_; }
    Failure failure() const { return failure_; }
    const char *code() const { return code_; }
    bool alreadyPaired() const { return alreadyPaired_; }

   private:
    static bool reached(uint32_t nowMs, uint32_t deadlineMs) {
        return static_cast<int32_t>(nowMs - deadlineMs) >= 0;
    }

    Phase phase_ = Phase::Idle;
    Failure failure_ = Failure::None;
    char code_[kCodeCapacity] = {0};
    bool alreadyPaired_ = false;
    bool checkRequested_ = false;
    uint32_t expiresAtMs_ = 0;
    uint32_t nextPollAtMs_ = 0;
};

// Which window the pairing task works for. There is one task at most: a
// request can hang for seconds after its page was left, and a second task
// beside it would need a second stack and a second handshake at the same
// time. A window that opens meanwhile is taken over by the task that still
// runs. Not thread-safe, guarded together with the Session.
class Worker {
   public:
    // A window opens. True when a task has to be created for it.
    bool open() {
        ++newest_;
        if (running_) return false;
        running_ = true;
        return true;
    }
    // That task could not be created.
    void notCreated() { running_ = false; }
    // The number of the window to work for now.
    uint32_t newest() const { return newest_; }
    bool isNewest(uint32_t window) const { return window == newest_; }
    // The task is done with `window`. True when a newer one waits for it,
    // false when it ends here.
    bool goesOnAfter(uint32_t window) {
        if (window != newest_) return true;
        running_ = false;
        return false;
    }
    bool running() const { return running_; }

   private:
    uint32_t newest_ = 0;
    bool running_ = false;
};

// The `detail` field of the pairing characteristic.
inline const char *bleDetail(Phase reported, const Session &session) {
    if (reported == Phase::Code) return session.code();
    if (reported == Phase::Failed) return failureName(session.failure());
    if (reported == Phase::Paired && session.alreadyPaired()) return "already";
    return "";
}

// ";phase;detail;expiresIn", appended to the characteristic's first five
// fields "MAC;chip;wifi;md5;version". Returns the length written (cut to
// fit, always terminated).
inline size_t formatBleFields(char *out, size_t capacity, Phase reported,
                              const Session &session, uint32_t nowMs) {
    if (out == nullptr || capacity == 0) return 0;
    const uint32_t expiresIn = reported == Phase::Code ? session.secondsLeft(nowMs) : 0;
    const int written = snprintf(out, capacity, ";%s;%s;%u", phaseName(reported),
                                 bleDetail(reported, session), static_cast<unsigned>(expiresIn));
    if (written < 0) {
        out[0] = '\0';
        return 0;
    }
    return static_cast<size_t>(written) < capacity ? static_cast<size_t>(written) : capacity - 1;
}

// "m:ss" for the screen.
inline void formatCountdown(char *out, size_t capacity, uint32_t seconds) {
    if (out == nullptr || capacity == 0) return;
    snprintf(out, capacity, "%u:%02u", static_cast<unsigned>(seconds / 60),
             static_cast<unsigned>(seconds % 60));
}

}  // namespace pairing_session
