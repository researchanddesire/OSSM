#include <unity.h>

#include <string>
#include <vector>

#include "VersionTrial.h"
#include "restart_rest_logic.h"

// Two rules keep the rod at rest after a start, and either is enough
// (ossmRestsAfterRestart()): the start itself, by its reason and by the mode
// that was open (restart_rest_logic.h), and the crash of a version that is new
// here or was sent back (VersionTrial.h). Both forget once the page has been up
// for ten seconds. Played together, on an OSSM on which nobody can press.

namespace {

constexpr uint64_t kOld = 0x1111;
constexpr uint64_t kNew = 0x2222;

// How a start ends.
enum class End {
    CrashBefore,  // before the first point of a new version
    CutBefore,    // the power goes
    CrashSoon,    // in the first ten seconds of the page or the menu
    CutSoon,
    DipSoon,    // the supply dips
    AskedSoon,  // a restart from a remote or an app
    CrashLate,  // after them
    CutLate,
    CrashInMode,  // in a mode, or on the page when there was no home
    CutInMode,
    Settles,  // two quiet minutes, then the power goes
};
constexpr End kEnds[] = {End::CrashBefore, End::CutBefore, End::CrashSoon, End::CutSoon,
                         End::DipSoon,     End::AskedSoon, End::CrashLate, End::CutLate,
                         End::CrashInMode, End::CutInMode, End::Settles};
constexpr int kEndCount = sizeof(kEnds) / sizeof(kEnds[0]);

bool crashes(End end) {
    return end == End::CrashBefore || end == End::CrashSoon || end == End::CrashLate ||
           end == End::CrashInMode;
}
bool comesThrough(End end) { return end != End::CrashBefore && end != End::CutBefore; }
bool isSoon(End end) {
    return end == End::CrashSoon || end == End::CutSoon || end == End::DipSoon ||
           end == End::AskedSoon;
}
bool inMode(End end) { return end == End::CrashInMode || end == End::CutInMode; }

// setup() and the button task, with what flash keeps.
struct Device {
    uint64_t slots[2] = {kOld, 0};
    int active = 0;
    VersionTrial::Note trialNote;
    bool modeOpen = false;  // restartRest's note: a mode was open, or it rested
    uint64_t hashed = 0;  // the image whose checksum is stored

    int reason = restart_rest::PowerOn;
    bool homed = false;

    uint64_t running() const { return slots[active]; }
    bool crashed() const { return reason == restart_rest::Panic; }

    // VersionTrial notes the crashes of the version that runs.
    bool keepsCrashes() const {
        const uint8_t givenUp = 4;
        return trialNote.settled != running() || trialNote.step == givenUp;
    }

    void install(uint64_t program) {
        slots[1 - active] = program;
        active = 1 - active;
        reason = restart_rest::Software;
    }

    // One start, until it ends. False when it went to the other program.
    bool start(End end) {
        homed = false;
        VersionTrial trial(trialNote);
        const VersionTrial::Act act =
            trial.begin({running(), slots[1 - active], "1.0.1", crashed(), true});
        if (act == VersionTrial::Act::GoBack) {
            trial.gaveUp();
            trialNote = trial.note();
            active = 1 - active;
            reason = restart_rest::Software;
            return false;
        }
        trialNote = trial.note();

        restart_rest::Start start;
        start.reason = reason;
        start.modeWasOpen = modeOpen;
        start.newImage = hashed != running();
        reason = crashes(end)            ? restart_rest::Panic
                 : end == End::DipSoon   ? restart_rest::Brownout
                 : end == End::AskedSoon ? restart_rest::Software
                                         : restart_rest::PowerOn;
        if (!comesThrough(end)) return true;

        const bool byStart = restart_rest::rests(start);
        modeOpen = byStart;
        hashed = running();
        trial.reached();
        homed = !byStart && !trial.hasCrashed();
        if (homed && trial.undone() != nullptr) trial.shown();
        if (!isSoon(end) || homed) {
            trial.crashSeen();
            modeOpen = homed && inMode(end);
        }
        if (homed && end == End::Settles) trial.settled();
        trialNote = trial.note();
        return true;
    }
};

Device settledDevice() {
    Device device;
    device.start(End::Settles);
    device.start(End::CutLate);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kOld, device.trialNote.settled);
    return device;
}

template <typename Play>
void everyOrder(int length, Play play) {
    int all = 1;
    for (int i = 0; i < length; ++i) all *= kEndCount;
    std::vector<End> ends(length);
    for (int number = 0; number < all; ++number) {
        int rest = number;
        for (int i = 0; i < length; ++i, rest /= kEndCount) ends[i] = kEnds[rest % kEndCount];
        play(ends);
    }
}

// The page is left up for more than ten seconds, then the OSSM is switched off
// and on. How often, until it homes again?
int switchedOnUntilItHomes(Device &device, End end) {
    int times = 0;
    for (int starts = 0; starts < 20; ++starts) {
        if (device.reason == restart_rest::PowerOn) ++times;
        while (!device.start(device.running() == kNew ? end : End::CutLate)) {}
        if (device.homed) return times;
    }
    return 99;
}

const char *const kNames[] = {"crash at once", "cut at once", "crash", "cut", "dip", "asked",
                             "late crash", "late cut", "crash in a mode", "cut in a mode", "settles"};

std::string nameOf(const std::vector<End> &ends) {
    std::string names;
    for (const End end : ends) names += std::string(names.empty() ? "" : ", ") + kNames[static_cast<int>(end)];
    return names;
}

}  // namespace

void setUp() {}
void tearDown() {}

// Whatever came before: a start after a crash rests, and so does the first one
// of a version that comes back. A power cut within the ten seconds changes
// nothing about that, and a power cut in a mode is remembered in the same way.
void test_no_start_that_nobody_asked_for_homes() {
    everyOrder(6, [](const std::vector<End> &ends) {
        Device device = settledDevice();
        device.install(kNew);
        bool inPlace = false;  // a mode was cut off or it rested, and nobody has seen that
        bool noted = false;    // the same of a crash of a new version
        for (const End end : ends) {
            bool byStart = device.crashed() || device.reason == restart_rest::Brownout || inPlace;
            bool rests = byStart || noted;
            if (!device.start(end)) {
                byStart = false;
                rests = noted = true;
                device.start(end);
            }
            if (!comesThrough(end)) {
                noted = noted || (device.keepsCrashes() && crashes(end));
                continue;
            }
            if (rests) TEST_ASSERT_FALSE_MESSAGE(device.homed, nameOf(ends).c_str());
            if (device.homed || !isSoon(end)) inPlace = noted = false;
            else inPlace = byStart;
            // Somebody asked for that restart, but not in a new version that
            // crashed.
            if (end == End::AskedSoon) inPlace = false;
            if (device.homed && inMode(end)) inPlace = true;
            if (device.keepsCrashes() && crashes(end)) noted = true;
        }
    });
}

// Any order of runs, then a new version that ends every run in the same way,
// until the OSSM homes: within two switchings off and on.
void test_nobody_ever_presses() {
    for (const End later : {End::CutLate, End::CrashBefore, End::CrashSoon, End::CrashLate,
                            End::CrashInMode, End::CutInMode}) {
        everyOrder(5, [&](const std::vector<End> &ends) {
            Device device = settledDevice();
            device.install(kNew);
            for (const End end : ends) device.start(end);
            // One that has settled is not sent back any more.
            if (device.trialNote.settled == kNew && crashes(later)) return;
            for (int i = 0; i < 4; ++i)
                TEST_ASSERT_LESS_OR_EQUAL_INT(2, switchedOnUntilItHomes(device, later));
        });
    }
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_no_start_that_nobody_asked_for_homes);
    RUN_TEST(test_nobody_ever_presses);
    return UNITY_END();
}
