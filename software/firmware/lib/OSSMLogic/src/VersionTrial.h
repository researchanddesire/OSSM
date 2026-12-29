#ifndef OSSM_VERSION_TRIAL_H
#define OSSM_VERSION_TRIAL_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// Whether a version that is new on this device stays, or the one before it
// comes back.
//
// A new version is on trial until it has run long enough to show that it works
// here, with this device's settings, network and accessories. A start of it
// that fails is counted. After three of them the device goes back to the one
// before.
//
// When it goes back depends on what is known about the other program. The one
// that settled last rests by itself, so it may start right after a crash. As
// long as none has settled nothing is known: the other one starts only where
// this one would move by itself as well. Any other program, left there by a
// tool on a cable, is not the one before, and this one stays.
//
// Two points in a start matter:
//   reached()  it is through its own start: screen, settings, hardware.
//   settled()  it has run for a while with all that comes after that. The
//              trial is over, and nothing is counted or stored any more.
//
// The program itself is compared with the one that settled last. The boot
// loader's own mark is not looked at.
//
// Kept free of Arduino and of the device it runs on, so the native tests
// (test_version_trial) can check it. The caller stores the note, says how the
// last run ended and switches the programs (services/newVersion.cpp).
class VersionTrial {
  public:
    static constexpr uint8_t kStarts = 3;           // failed ones, then back
    static constexpr uint32_t kSettledMs = 120000;  // from the start
    // A device that rests after a crash says so on a page. Up for this long,
    // the page counts as seen: somebody who switches the device off and on
    // after it wants it to go on. The way out where there is no button, or a
    // broken one. A power cut before that still finds the rest.
    static constexpr uint32_t kCrashSeenMs = 10000;
    // The starts that tell of a version that was sent back. Then it counts as
    // read, for the same devices.
    static constexpr uint8_t kShows = 3;

    // What outlasts a restart and a power cut. Stored as it is, in one write;
    // all zero when nothing is stored.
    struct Note {
        uint64_t settled = 0;  // the program that settled last
        uint64_t tried = 0;    // the one on trial, or the last one given up
        char name[12] = {};    // its version, to show
        uint8_t step = 0;      // how far its last start came
        uint8_t failed = 0;    // its starts that failed (kUnread)
        uint8_t crashed = 0;   // kCrash, kWayBack: what nobody has seen yet
        uint8_t shown = 0;     // the starts that told it was sent back
    };
    static_assert(sizeof(Note) == 32, "the note is stored as it is");

    enum class Act : uint8_t {
        Nothing,
        Store,   // the note has changed
        GoBack,  // to the version before: gaveUp(), or stays() if it can't start
    };

    VersionTrial() = default;
    explicit VersionTrial(const Note &stored) : note_(stored) {}

    struct Start {
        // A part of the program's own checksum, 0 when it has none.
        uint64_t program = 0;
        // The same of the other program on this device, 0 when there is none.
        uint64_t other = 0;
        const char *version = nullptr;
        // The last run ended in a crash or a watchdog's restart.
        bool crashed = false;
        // A start that did not come as far as reached() counts whatever ended
        // it. Without this only crashes count.
        bool cutCounts = false;
        // Somebody switched the device on or asked for a restart: neither a
        // crash nor a dip in the supply.
        bool asked = false;
        // But that came out of a rest, from where nobody can see the device:
        // it rests again.
        bool rested = false;
        // The device rests in this start for a reason of its own, which
        // nobody has seen yet.
        bool unseen = false;
    };

    // First thing in every start.
    Act begin(const Start &start) {
        program_ = start.program;
        if (program_ == 0) return Act::Nothing;
        const Step last = step();
        const bool rests = start.crashed || start.rested;
        if (onTrial()) {
            if (last == Step::Alone && (!rests || note_.crashed)) return Act::Nothing;
            const bool failed = start.crashed || (start.cutCounts && last == Step::Started);
            if (failed && note_.failed < (note_.crashed ? kUnread : kStarts)) ++note_.failed;
            if (rests) note_.crashed = kCrash;
            if (last == Step::Alone) return Act::Store;
            step(Step::Started);
            if (note_.failed < kStarts) return Act::Store;
            return goesBack(start);
        }
        // Another program was on trial: that is over. If it is still here and
        // did not come through its own start, it was sent back, by the boot
        // loader if not by gaveUp().
        const bool sentBack = note_.tried != 0 && note_.tried == start.other &&
                              start.other != program_ &&
                              (last == Step::Started || last == Step::GivenUp);
        if (sentBack) copy(undone_, note_.name);
        // That outlasts it (hasCrashed()), also when the power went while it
        // was being sent back and it starts once more.
        const uint8_t crashed = sentBack ? note_.crashed | kWayBack
                                         : note_.tried == program_ ? note_.crashed : 0;
        if (program_ == note_.settled) {
            if (last == Step::None) return Act::Nothing;
            if (last == Step::GivenUp) {
                // This version's own crash, as long as it has news to tell.
                if (!sentBack || !rests || note_.crashed) return Act::Nothing;
                note_.crashed = kCrash;
                return Act::Store;
            }
            if (sentBack) gaveUp();
            else settle();
            note_.crashed = crashed;
            return Act::Store;
        }
        // Its first start. Never back to a program that was just sent back:
        // two that both fail would take turns for good.
        settle();
        note_.tried = program_;
        copy(note_.name, start.version);
        // Without room for the note every start looks like the first one.
        note_.crashed = rests ? kCrash : crashed;
        step(sentBack ? Step::Alone : Step::Started);
        return Act::Store;
    }

    // After Act::GoBack: the other program can run and starts next, or it
    // can't, and this one goes on without another look. Store the note before
    // the programs are switched, and don't switch them when it can't be
    // stored: the version before would not know why it starts.
    void gaveUp() {
        // Without a settled one this is a start that may move.
        note_.crashed = note_.settled ? note_.crashed | kWayBack : 0;
        step(Step::GivenUp);
    }
    void stays() {
        note_.crashed &= kCrash;
        step(Step::Alone);
    }

    // The two points. True when the note has changed.
    bool reached() {
        if (!onTrial() || step() != Step::Started) return false;
        step(Step::Reached);
        return true;
    }
    bool settled() {
        if (!onTrial()) return false;
        note_.settled = program_;
        settle();
        return true;
    }

    // False when the other program is not one to go back to.
    bool hasWayBack() const { return step() != Step::Alone; }

    bool onTrial() const { return program_ != 0 && note_.tried == program_ && step() != Step::GivenUp; }

    // This version has crashed and has not settled, or it is back for another
    // one that failed, and nobody has seen that yet (crashSeen()). A device
    // that moves by itself after a start asks first: nobody asked for this
    // start, and somebody may still be where the last run left them.
    bool hasCrashed() const { return note_.crashed && (onTrial() || undone() != nullptr); }

    // The page about it was up for kCrashSeenMs, or somebody has answered it.
    // The next start moves by itself again, unless another crash comes before
    // it. The failed starts stay counted. True when the note has changed.
    bool crashSeen() {
        if (!note_.crashed) return false;
        note_.crashed = 0;
        if (note_.failed > kStarts) note_.failed = kStarts;
        return true;
    }

    // The version that was sent back, or nullptr. shown(): this start has told
    // it, once per start. read(): somebody has read it, and it is over. Both
    // are true when the note has changed.
    const char *undone() const { return undone_[0] ? undone_ : nullptr; }
    bool shown() {
        if (!tells()) return false;
        if (++note_.shown >= kShows) settle();
        return true;
    }
    bool read() {
        undone_[0] = 0;
        if (!tells()) return false;
        settle();
        return true;
    }

    const Note &note() const { return note_; }

  private:
    enum class Step : uint8_t {
        None,     // nothing on trial
        Started,  // not as far as reached()
        Reached,
        Alone,    // there is nothing to go back to
        GivenUp,
    };

    // `failed` when the way back has waited for its page: goesBack().
    static constexpr uint8_t kUnread = kStarts + 1;
    static constexpr uint8_t kCrash = 1;
    static constexpr uint8_t kWayBack = 2;

    // Enough failed starts. Which program is the other one?
    Act goesBack(const Start &start) {
        if (note_.settled != 0 && start.other == note_.settled) return Act::GoBack;
        if (note_.settled != 0 || start.other == 0 || start.other == program_) {
            stays();
            return Act::Store;
        }
        // Nothing is known about it. So it waits for a start in which this one
        // would move as well.
        if (!start.asked || start.rested) return Act::Store;
        // With a page that nobody could read yet it waits, but not longer than
        // for one more failed start or one more of these: a version that can't
        // keep the page up would stay for good.
        if ((note_.crashed || start.unseen) && note_.failed < kUnread) {
            note_.failed = kUnread;
            note_.crashed = kCrash;
            return Act::Store;
        }
        return Act::GoBack;
    }

    Step step() const { return static_cast<Step>(note_.step); }
    void step(Step step) { note_.step = static_cast<uint8_t>(step); }

    // The note still has the news of a version that was sent back.
    bool tells() const {
        return program_ != 0 && program_ == note_.settled && step() == Step::GivenUp;
    }

    // Nothing is on trial any more.
    void settle() {
        const uint64_t settled = note_.settled;
        note_ = Note();
        note_.settled = settled;
    }

    static void copy(char (&to)[12], const char *from) {
        size_t length = 0;
        while (from != nullptr && length < sizeof(to) - 1 && from[length] != 0) ++length;
        memset(to, 0, sizeof(to));
        if (length > 0) memcpy(to, from, length);
    }

    Note note_;
    uint64_t program_ = 0;
    char undone_[12] = {};
};

#endif  // OSSM_VERSION_TRIAL_H
