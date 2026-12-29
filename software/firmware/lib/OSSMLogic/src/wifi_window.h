#pragma once

#include <atomic>
#include <cstdint>
#include <string>

// When a Bluetooth write may change the machine's Wi-Fi network: the legacy
// Wi-Fi characteristic (`set:wifi:<ssid>|<password>`), the pairing
// characteristic (`9;<ssid>;<password>`) and RAD BLE's Wi-Fi requests all ask
// here before they save anything.
//
// A machine that is without Wi-Fi (OfflineWait), or not yet paired to a
// dashboard account, is still being set up and takes new credentials. Once it
// is online and paired, new credentials are taken only while its Wi-Fi or pairing page is
// on the screen, a page somebody opened on the machine with its own button.
// Never while a play mode runs: joining a network takes the radio away for
// seconds.
namespace wifi_window {

enum class Verdict {
    Allow,         // save the credentials and connect
    LockedOnline,  // online and paired, no setup page on the screen
    BusyMotion,    // a play mode runs
    BusyJoining,   // a network is being tried, from the setup page or Bluetooth
};

// A paired machine counts as without Wi-Fi only after this long without it. It
// is off its network for some seconds after every start, after a short break,
// and while it looks for networks, which a client may ask for at any time.
inline constexpr std::uint32_t OFFLINE_AFTER_MS = 60000;

// Decides when that is. The machine looks every few seconds and before each
// decision, so nobody has to report when the network went away.
class OfflineWait {
  public:
    // The minute starts: the station was first asked to connect, or is about to
    // look for networks. A machine that counts as without Wi-Fi goes on doing
    // so until it is connected.
    void begin(std::uint32_t nowMs) {
        sinceMs_ = nowMs;
        begun_ = true;
    }

    bool offline(bool connected, std::uint32_t nowMs) {
        if (connected) {
            begin(nowMs);
            offline_ = false;
        } else if (begun_ && static_cast<std::int32_t>(nowMs - sinceMs_) >=
                                 static_cast<std::int32_t>(OFFLINE_AFTER_MS)) {
            offline_ = true;
        }
        return offline_;
    }

  private:
    std::uint32_t sinceMs_ = 0;
    bool begun_ = false;
    bool offline_ = false;
};

// What a client reads for "connected" after it has sent a network. The app asks
// for half a minute and takes the first yes for a success. That has to be the
// network it sent: while the OSSM still tries it, and for a minute after it
// could not join, the answer is no, although the OSSM may be on its old one.
//
// The connect task tells it how the login goes, the Bluetooth host task asks.
class JoinAnswer {
  public:
    static constexpr std::uint32_t HOLD_MS = 60000;

    void began() { state_ = State::Trying; }

    void ended(bool joined, std::uint32_t nowMs) {
        failedAtMs_ = nowMs;
        state_ = joined ? State::Plain : State::Failed;
    }

    bool connected(bool stationConnected, std::uint32_t nowMs) {
        State failed = State::Failed;
        // A second more on both sides: the question may have taken its time a
        // moment before the login ended.
        if (failed == state_ && nowMs + 1000 - failedAtMs_ >= HOLD_MS + 1000) {
            // Unless the next login began this moment.
            state_.compare_exchange_strong(failed, State::Plain);
        }
        return stationConnected && state_ == State::Plain;
    }

  private:
    enum class State : std::uint8_t { Plain, Trying, Failed };

    std::atomic<State> state_{State::Plain};
    std::atomic<std::uint32_t> failedAtMs_{0};
};

// online is the opposite of OfflineWait::offline(). isPaired is the dashboard's
// last known answer; pass false while it is not known.
inline Verdict decide(bool online, bool isPaired, bool setupPageShown,
                      bool motionRunning) {
    if (motionRunning) return Verdict::BusyMotion;
    if (!online || !isPaired || setupPageShown) return Verdict::Allow;
    return Verdict::LockedOnline;
}

// Whether a press or a menu request may open the setup network, which has no
// password: whoever joins it can set the machine's network in a browser. The
// machine's own button always may. Everything else follows the rule above, or a
// short break would be enough to open it from a distance.
inline bool mayOpenSetup(bool online, bool isPaired, bool pressedOnDevice) {
    return pressedOnDevice || decide(online, isPaired, false, false) == Verdict::Allow;
}

// The Wi-Fi setup page and the pairing page, by state machine state name
// (src/ossm/state/machine.h), the steps that lead into them included.
inline bool isSetupPage(const std::string &state) {
    return state == "wifi" || state == "wifi.idle" || state == "pairing" ||
           state == "pairing.idle" || state == "pairing.wifi" ||
           state == "pairing.wifi.idle";
}

// The characteristic's answer for a refusal; nullptr for Allow.
inline const char *refusal(Verdict verdict) {
    switch (verdict) {
        case Verdict::LockedOnline:
            return "fail:wifi:locked";
        case Verdict::BusyMotion:
            return "fail:wifi:busy_motion";
        case Verdict::BusyJoining:
            return "fail:wifi:busy";
        case Verdict::Allow:
            break;
    }
    return nullptr;
}

}  // namespace wifi_window
