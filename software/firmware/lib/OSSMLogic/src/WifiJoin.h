#ifndef OSSM_WIFI_JOIN_H
#define OSSM_WIFI_JOIN_H

#include <stddef.h>
#include <stdint.h>

// Joins the network that a person saved on the Wi-Fi setup page, and finds
// out why when it can't. The remote has the same class (services/wifiJoin.h in
// its firmware): change both together.
//
// WiFiManager has a save of its own, but it does everything in one go. After a
// mistyped password it tried for two and a half minutes. It put the new
// network in the place of the old one before the first try, and it never said
// that it had failed (researchanddesire/rad-app#3878).
//
// So this decides, in each pass of the setup network's task, what comes next:
// wait until the phone has its answer, leave the network the OSSM is on, log
// in, log in again after a pause, or give up with a reason. The new network is
// stored only once the OSSM is on it.
//
// Kept free of Arduino, so the native tests (test_wifi_join) can check it.
// services/setup_join.cpp does the work.
class WifiJoin {
  public:
    enum class Act : uint8_t {
        Nothing,
        Begin,   // log in to the network
        Leave,   // end this connection or login; the next one comes later
        Keep,    // the OSSM is on the network: store it
        GiveUp,  // end the login; outcome() says why
    };

    enum class Outcome : uint8_t {
        None,  // no network was saved, or the OSSM still tries it
        Joined,
        WrongPassword,
        NotFound,
        NotJoined,  // the router is there, but did not let the OSSM in
    };

    // Why the station is not on its network, as the Wi-Fi driver numbers it
    // (wifi_err_reason_t). setup_join.cpp compares them with the driver's.
    static constexpr uint8_t kNoReason = 0;
    static constexpr uint8_t kOwnLeaving = 8;
    static constexpr uint8_t kBadMic = 14;
    static constexpr uint8_t kNoHandshake = 15;
    static constexpr uint8_t kNoNetwork = 201;
    static constexpr uint8_t kLoginFailed = 202;
    static constexpr uint8_t kHandshakeTimeout = 204;
    static constexpr uint8_t kNoFittingSecurity = 210;
    static constexpr uint8_t kSecurityTooWeak = 211;

    // The setup network follows the station to the router's channel, and some
    // phones drop off at that. Their page has arrived by then.
    static constexpr uint32_t kAnswerMs = 1500;
    static constexpr uint8_t kTries = 3;
    // A router that is busy also refuses a login now and then, but not twice
    // in a row.
    static constexpr uint8_t kRefusals = 2;
    static constexpr uint32_t kPauseMs = 1000;
    // For all tries together. A router that gives no address ends here.
    static constexpr uint32_t kLimitMs = 30000;
    // WPA2 and WPA3 passwords have at least this many characters.
    static constexpr size_t kShortestPassword = 8;

    // The driver has something to say about a try with this reason. The end
    // of a connection that the OSSM itself wanted says nothing.
    static constexpr bool tells(uint8_t reason) {
        return reason != kNoReason && reason != kOwnLeaving;
    }

    // A person saved a network; an earlier one is given up. The length is 0
    // for a network without a password.
    void ask(size_t passwordLength, uint32_t nowMs) {
        *this = WifiJoin();
        step_ = Step::Asked;
        sinceMs_ = nowMs;
        open_ = passwordLength == 0;
        tooShort_ = !open_ && passwordLength < kShortestPassword;
    }

    // Call it often. `joined`: the station is on a network and has an
    // address. `reason`: why it is not, once the driver has said so since the
    // last call (tells()).
    Act next(bool joined, uint8_t reason, uint32_t nowMs) {
        // The millisecond counter wraps after 49 days; the subtractions hold
        // across the wrap.
        switch (step_) {
            case Step::Idle:
                return Act::Nothing;
            case Step::Asked:
                if (tooShort_) return giveUp(Outcome::WrongPassword);
                if (nowMs - sinceMs_ < kAnswerMs) return Act::Nothing;
                beganMs_ = nowMs;
                if (!joined) return begin();
                step_ = Step::Leaving;
                return Act::Leave;
            case Step::Leaving:
                // The driver reports the end of the old connection a moment
                // later. Until then it looks as if the new one was there.
                if (!joined) return begin();
                break;
            case Step::Trying:
                if (joined) return finish(Outcome::Joined, Act::Keep);
                if (tells(reason)) {
                    count(reason);
                    if (refusals_ >= kRefusals || tries_ >= kTries) {
                        return giveUp(why());
                    }
                    step_ = Step::Pausing;
                    sinceMs_ = nowMs;
                    return Act::Leave;
                }
                break;
            case Step::Pausing:
                break;
        }
        if (nowMs - beganMs_ >= kLimitMs) return giveUp(why());
        if (step_ == Step::Pausing && nowMs - sinceMs_ >= kPauseMs) {
            return begin();
        }
        return Act::Nothing;
    }

    // Nobody waits for it any more: the setup page was left.
    void cancel() { *this = WifiJoin(); }

    bool running() const { return step_ != Step::Idle; }
    Outcome outcome() const { return outcome_; }

  private:
    enum class Step : uint8_t { Idle, Asked, Leaving, Trying, Pausing };

    Act begin() {
        ++tries_;
        step_ = Step::Trying;
        return Act::Begin;
    }

    Act finish(Outcome outcome, Act act) {
        step_ = Step::Idle;
        outcome_ = outcome;
        return act;
    }

    Act giveUp(Outcome outcome) { return finish(outcome, Act::GiveUp); }

    void count(uint8_t reason) {
        switch (reason) {
            case kNoNetwork:
                ++misses_;
                break;
            case kBadMic:
            case kNoHandshake:
            case kLoginFailed:
            case kHandshakeTimeout:
                ++refusals_;
                break;
            case kNoFittingSecurity:
            case kSecurityTooWeak:
                // The network has a password and none was typed. Another try
                // would end the same way.
                if (open_) refusals_ = kRefusals;
                break;
            default:
                break;
        }
    }

    Outcome why() const {
        if (refusals_ >= kRefusals) return Outcome::WrongPassword;
        // The last try can end without a word from the driver, and then the
        // network was there.
        if (tries_ > 0 && misses_ == tries_) return Outcome::NotFound;
        return Outcome::NotJoined;
    }

    Step step_ = Step::Idle;
    Outcome outcome_ = Outcome::None;
    bool open_ = false;      // saved without a password
    bool tooShort_ = false;  // no network has a password that short
    uint8_t tries_ = 0;
    uint8_t refusals_ = 0;  // tries that ended with a refused login
    uint8_t misses_ = 0;    // tries that did not find the network
    uint32_t sinceMs_ = 0;  // when it was asked for, or the pause began
    uint32_t beganMs_ = 0;  // when the first try began
};

#endif  // OSSM_WIFI_JOIN_H
