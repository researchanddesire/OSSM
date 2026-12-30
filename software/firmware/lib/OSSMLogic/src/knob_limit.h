#pragma once

#include <algorithm>
#include <cstdint>
#include <optional>

// Who has the speed while a Bluetooth controller plays. The wired remote's
// knob caps the speed a controller asks for, until a controller switches that
// cap off and sets the speed alone. Two rules stand above the controller's
// choice, so that the person at the machine always has a knob that slows it
// down. Pure logic; services/knobLimit.h is the firmware side.
namespace knob_limit {

// The controllers that switched the cap off. The choice is theirs only while
// they are connected: when the last of them has gone, the cap comes back.
class Requests {
  public:
    // As many links as the Bluetooth controller of an ESP32 can hold.
    static constexpr int capacity = 9;

    // False when there is no room: the cap then stays.
    bool switchOff(uint16_t connection) {
        for (int index = 0; index < count_; ++index)
            if (connections_[index] == connection) return true;
        if (count_ == capacity) return false;
        connections_[count_++] = connection;
        switchedOff_ = true;
        return true;
    }

    // Any controller can switch the cap on again, for all of them.
    void switchOn() {
        count_ = 0;
        switchedOff_ = false;
    }

    void disconnected(uint16_t connection) {
        for (int index = 0; index < count_; ++index) {
            if (connections_[index] != connection) continue;
            connections_[index] = connections_[--count_];
            return;
        }
    }

    // The cap is off and nobody who asked for that is left: it is about to
    // come back (comesBack()).
    bool comingBack() const { return switchedOff_ && count_ == 0; }

    // True once, when the cap was off and nobody who asked for that is left.
    bool comesBack() {
        if (!comingBack()) return false;
        switchedOff_ = false;
        return true;
    }

  private:
    uint16_t connections_[capacity] = {};
    int count_ = 0;
    bool switchedOff_ = false;
};

// A hand that turns the knob down while a controller has the speed alone. From
// then on the knob caps the speed again, whatever the controllers ask for and
// whoever starts the mode again over Bluetooth. It ends when the person turns
// the knob all the way up, starts a mode with the button, or turns the knob up
// with no controller connected.
//
// A knob nobody touches changes nothing, wherever it rests. Neither does a
// wired remote that is not there or is pulled out: its screen, on the same
// cable, then no longer answers.
//
// A remote whose screen has failed still has a knob. Without the screen the
// knob proves itself: it stands still, clearly above zero, and still where it
// was at the screen's last answer. An input with no remote on it can't: the
// board pulls it to zero (47 kOhm on revision 2.3), an open one without that
// resistor wanders, and pulling the remote out makes it jump. From then on the
// knob counts as it does with a screen.
class HandOnKnob {
  public:
    // The averaged reading of a knob at rest moves by less than 1 %.
    static constexpr float turnPercent = 5.0f;
    static constexpr float fullPercent = 95.0f;
    // One look: the lowest and the highest reading of this long.
    static constexpr uint32_t lookMs = 100;
    static constexpr int leastReadings = 3;
    // No play page read the knob, or the remote's screen did not answer, for
    // this long: the next look starts afresh.
    static constexpr uint32_t gapMs = 1000;
    // Without the screen: a knob that moved no more than this for this long.
    static constexpr float stillPercent = 2.0f;
    static constexpr uint32_t stillMs = 2000;

    struct Reading {
        float percent;              // the averaged reading
        uint32_t screenAnswers;     // transfers the remote's screen has taken
        bool screenMissing;         // it did not take the last one
        bool controllerAlone;       // the cap is off and a controller has set a speed
        bool controllerConnected;
    };

    void read(const Reading &reading, uint32_t nowMs) {
        if (!seen_ || nowMs - readAtMs_ > gapMs) {
            startAfresh();
            // Since then the knob may have been turned with nobody looking.
            // While it holds, only the knob that was there may give the speed
            // back, so the page before still counts.
            if (!holds_) {
                knobAtAnswer_.reset();
                answersSeen_ = reading.screenAnswers;
            }
        }
        if (reading.screenAnswers != answersSeen_ && !reading.screenMissing) {
            answersSeen_ = reading.screenAnswers;
            knobAtAnswer_ = reading.percent;
        }
        seen_ = true;
        readAtMs_ = nowMs;
        if (holds_) level_ = std::min(level_, reading.percent);
        const bool watched = holds_ || reading.controllerAlone;
        if (!watched) startAfresh();
        const bool screenGone = reading.screenMissing && nowMs - answeredAtMs_ > gapMs;
        lookForKnobAlone(screenGone, reading.percent, nowMs);
        if (reading.screenMissing && !knobAlone_) {
            // A transfer that the screen missed costs the look in progress.
            // Without an answer for longer the remote has gone, and where its
            // knob rested counts no more.
            readings_ = 0;
            turned_ = false;
            if (screenGone) hasRest_ = false;
            return;
        }
        if (!reading.screenMissing) answeredAtMs_ = nowMs;
        if (!watched) return;
        if (readings_ == 0) {
            lookFromMs_ = nowMs;
            answersBefore_ = reading.screenAnswers;
            low_ = high_ = reading.percent;
        }
        low_ = std::min(low_, reading.percent);
        high_ = std::max(high_, reading.percent);
        ++readings_;
        if (readings_ < leastReadings || nowMs - lookFromMs_ < lookMs) return;
        readings_ = 0;
        if (holds_) lookWhileHeld(reading);
        else lookForTurn(reading);
    }

    // The knob caps the speed, whatever the controllers switched off.
    bool holds() const { return holds_; }
    // How far the knob is up. It falls at once and rises look by look.
    float level() const { return level_; }

    // The person started a mode with the button on the machine.
    void startedAtMachine() {
        holds_ = false;
        startAfresh();
    }

  private:
    void startAfresh() {
        readings_ = 0;
        hasRest_ = false;
        turned_ = false;
    }

    // The knob of a remote whose screen has failed. It stays one until the
    // screen answers again, also while it is turned and on the next page.
    void lookForKnobAlone(bool screenGone, float percent, uint32_t nowMs) {
        if (!screenGone) {
            knobAlone_ = still_ = false;
            return;
        }
        if (knobAlone_) return;
        stillLow_ = still_ ? std::min(stillLow_, percent) : percent;
        stillHigh_ = still_ ? std::max(stillHigh_, percent) : percent;
        const bool jumped = knobAtAnswer_ && (percent < *knobAtAnswer_ - turnPercent || percent > *knobAtAnswer_ + turnPercent);
        if (!still_ || jumped || stillLow_ < turnPercent || stillHigh_ - stillLow_ > stillPercent) {
            still_ = true;
            stillFromMs_ = nowMs;
            stillLow_ = stillHigh_ = percent;
            return;
        }
        knobAlone_ = nowMs - stillFromMs_ >= stillMs;
    }

    bool answeredSince(uint32_t answers, const Reading &reading) const {
        return knobAlone_ || reading.screenAnswers != answers;
    }

    void lookForTurn(const Reading &reading) {
        if (!hasRest_) {
            hasRest_ = true;
            rest_ = low_;
            return;
        }
        if (high_ > rest_ - turnPercent) {
            turned_ = false;
            rest_ = std::max(rest_, low_);
            return;
        }
        // Down in every reading of this look. A remote that was pulled out
        // reads low as well, so its screen has to answer once more first.
        if (!turned_) {
            turned_ = true;
            answersAtTurn_ = reading.screenAnswers;
            return;
        }
        if (!answeredSince(answersAtTurn_, reading)) return;
        holds_ = true;
        level_ = reading.percent;
        lowest_ = low_;
        startAfresh();
    }

    void lookWhileHeld(const Reading &reading) {
        if (!answeredSince(answersBefore_, reading)) return;
        level_ = reading.percent;
        const bool turnedUp = !reading.controllerConnected && low_ >= lowest_ + turnPercent;
        lowest_ = std::min(lowest_, low_);
        if (low_ >= fullPercent || turnedUp) startedAtMachine();
    }

    bool holds_ = false;
    float level_ = 0;
    float lowest_ = 0;
    // Where the knob rested: the highest it stayed since a controller has
    // had the speed alone.
    float rest_ = 0;
    bool hasRest_ = false;
    bool turned_ = false;
    uint32_t answersAtTurn_ = 0;
    // Where the knob was at the screen's last answer.
    std::optional<float> knobAtAnswer_;
    uint32_t answersSeen_ = 0;
    // The screen has failed and the knob counts without it.
    bool knobAlone_ = false;
    bool still_ = false;
    float stillLow_ = 0;
    float stillHigh_ = 0;
    uint32_t stillFromMs_ = 0;
    // The look in progress.
    int readings_ = 0;
    uint32_t lookFromMs_ = 0;
    uint32_t answersBefore_ = 0;
    float low_ = 0;
    float high_ = 0;
    bool seen_ = false;
    uint32_t readAtMs_ = 0;
    uint32_t answeredAtMs_ = 0;
};

struct SpeedSources {
    float knob;                         // where the knob stands
    std::optional<float> asked;         // what a controller asks for, while one does
    bool capped;                        // the knob caps it, by a controller's choice
    std::optional<float> heldLevel;     // the knob caps it, because a hand holds it down
    bool controllerSpokeLast;           // since the knob was last turned below the speed
};

// The machine's speed. What a controller asks for is the most it gets: the
// knob only ever lowers it, also while it is on its way back up. Without a
// controller's word the knob is the speed.
inline float machineSpeed(const SpeedSources &from) {
    if (!from.asked) return from.knob;
    if (from.capped) return from.knob * *from.asked / 100;
    if (from.heldLevel) return std::min(*from.heldLevel, from.knob) * *from.asked / 100;
    return from.controllerSpokeLast ? *from.asked : std::min(from.knob, *from.asked);
}

// A mode that opens forgets what a controller asked for, and without that the
// knob is the speed. Two modes open at the controller's zero instead, wherever
// the knob is:
// - One that a controller starts while it has the speed alone
//   (guard_logic::startsUnderBluetoothSpeed).
// - One that opens while only a hand on the knob holds the controller back.
//   The person turns the knob up to give the controller its speed back, not to
//   set the speed with it. A start with the button has ended the hold before.
// This is the whole rule. startModeSpeed() (src/ossm/state/ble.cpp) asks it for
// every mode, and test_knob_limit runs that function.
inline bool opensAtControllerZero(bool startsUnderBluetoothSpeed, bool capped, bool handHolds) {
    return startsUnderBluetoothSpeed || (handHolds && !capped);
}

}  // namespace knob_limit
