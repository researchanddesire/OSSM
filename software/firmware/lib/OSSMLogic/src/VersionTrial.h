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
// that fails is counted. After three of them the device goes back to the other
// program it holds.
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

    // What outlasts a restart and a power cut. Stored as it is, in one write;
    // all zero when nothing is stored.
    struct Note {
        uint64_t settled = 0;  // the program that settled last
        uint64_t tried = 0;    // the one on trial, or the last one given up
        char name[12] = {};    // its version, to show
        uint8_t step = 0;      // how far its last start came
        uint8_t failed = 0;    // its starts that failed
        uint8_t crashed = 0;   // one of its starts ended in a crash
        uint8_t spare = 0;
    };
    static_assert(sizeof(Note) == 32, "the note is stored as it is");

    enum class Act : uint8_t {
        Nothing,
        Store,   // the note has changed
        GoBack,  // the last start was one too many: gaveUp() or stays()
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
    };

    // First thing in every start.
    Act begin(const Start &start) {
        program_ = start.program;
        if (program_ == 0) return Act::Nothing;
        const Step last = step();
        if (onTrial()) {
            if (last == Step::Alone && (!start.crashed || note_.crashed)) return Act::Nothing;
            if (start.crashed) note_.crashed = 1;
            if (last == Step::Alone) return Act::Store;
            const bool failed = start.crashed || (start.cutCounts && last == Step::Started);
            if (failed && note_.failed < kStarts) ++note_.failed;
            step(Step::Started);
            return note_.failed < kStarts ? Act::Store : Act::GoBack;
        }
        // Another program was on trial: that is over. If it is still here and
        // did not come through its own start, it was sent back, by the boot
        // loader if not by gaveUp().
        const bool sentBack = note_.tried != 0 && note_.tried == start.other &&
                              start.other != program_ &&
                              (last == Step::Started || last == Step::GivenUp);
        if (sentBack) copy(undone_, note_.name);
        // Its crash outlasts it (hasCrashed()), also when the power went while
        // it was being sent back and it starts once more.
        const bool crashed = sentBack ? note_.crashed || (last == Step::Started && start.crashed)
                                      : note_.crashed && note_.tried == program_;
        if (program_ == note_.settled) {
            if (last == Step::None || last == Step::GivenUp) return Act::Nothing;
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
        note_.crashed = crashed;
        step(sentBack ? Step::Alone : Step::Started);
        return Act::Store;
    }

    // After Act::GoBack: the other program can run and starts next, or there
    // is none, and this one goes on without another look. Store the note
    // before the programs are switched.
    void gaveUp() { step(Step::GivenUp); }
    void stays() { step(Step::Alone); }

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

    bool onTrial() const { return program_ != 0 && note_.tried == program_ && step() != Step::GivenUp; }

    // This version has crashed since it came, and has not settled, or it is
    // back after another one crashed, and nobody has read so (told()). A
    // device that moves by itself after a start asks first: somebody may
    // still be where the crash left them.
    bool hasCrashed() const { return note_.crashed && (onTrial() || undone() != nullptr); }

    // The version that was sent back, or nullptr. It is told once: told() is
    // true when the note has changed.
    const char *undone() const { return undone_[0] ? undone_ : nullptr; }
    bool told() {
        undone_[0] = 0;
        if (program_ == 0 || program_ != note_.settled || step() != Step::GivenUp) return false;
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

    Step step() const { return static_cast<Step>(note_.step); }
    void step(Step step) { note_.step = static_cast<uint8_t>(step); }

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
