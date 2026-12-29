#include <unity.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "VersionTrial.h"

// Whether a new version stays or the one before it comes back
// (lib/OSSMLogic/src/VersionTrial.h), played on a device with two program
// slots, a boot loader and a store that can be cut off or full.

namespace {

using Act = VersionTrial::Act;

constexpr uint64_t kOld = 0x1111;
constexpr uint64_t kNew = 0x2222;
constexpr uint64_t kNext = 0x3333;

const char *nameOf(uint64_t program) {
    return program == kOld ? "1.0.1" : program == kNew ? "1.0.2" : "1.0.3";
}

// How a start ends.
enum class End {
    CrashBefore,  // before reached()
    CutBefore,    // the power goes, or somebody resets it
    CrashAfter,   // between the two points, in the first ten seconds
    CutAfter,
    RestartAfter,  // somebody asks for it
    CrashLate,     // once its page has been up for ten seconds
    CutLate,
    Settles,  // it would come to settled(), then the power goes
};
constexpr End kEnds[] = {End::CrashBefore,  End::CutBefore, End::CrashAfter, End::CutAfter,
                         End::RestartAfter, End::CrashLate, End::CutLate,    End::Settles};
constexpr int kEndCount = sizeof(kEnds) / sizeof(kEnds[0]);

bool crashes(End end) {
    return end == End::CrashBefore || end == End::CrashAfter || end == End::CrashLate;
}
bool comesThrough(End end) { return end != End::CrashBefore && end != End::CutBefore; }
bool isLong(End end) {
    return end == End::CrashLate || end == End::CutLate || end == End::Settles;
}

// The device's side of services/newVersion.cpp.
struct Device {
    uint64_t slots[2] = {kOld, 0};
    int active = 0;
    // The boot loader starts a new program once, and goes back by itself when
    // it has not been confirmed by the next start.
    bool loaderGoesBack = false;
    enum Mark { Fine, New, Tried } mark = Fine;
    bool cutCounts = true;

    VersionTrial::Note note;
    int writes = 0;
    // The store refuses these writes, by number; -1: all of them.
    int refusedFrom = 1 << 30;
    int refusedTo = 1 << 30;
    // The power goes at this write, before (0) or after (1) it is in flash.
    int cutAt = -1;
    bool cutAfterwards = false;
    bool off = false;

    bool lastCrashed = false;
    int starts = 0;
    int looks = 0;  // at the whole other program
    bool homed = false;
    std::string told;
    int shows = 0;         // the starts that told it
    bool pressed = false;  // somebody presses the page after a crash at once

    explicit Device(bool goesBack = false) : loaderGoesBack(goesBack) {}

    uint64_t running() const { return slots[active]; }

    VersionTrial::Start startOf(bool crashed) const {
        return {running(), slots[1 - active], nameOf(running()), crashed, cutCounts};
    }

    void install(uint64_t program) {
        slots[1 - active] = program;
        active = 1 - active;
        mark = New;
        lastCrashed = false;
    }

    void store(const VersionTrial &trial) {
        if (off) return;
        const int number = writes++;
        if (number == cutAt && !cutAfterwards) {
            off = true;
            return;
        }
        // What can't be stored is erased, so that nothing is counted by it.
        note = number >= refusedFrom && number < refusedTo ? VersionTrial::Note() : trial.note();
        if (number == cutAt) off = true;
    }

    // One start, until it ends. False when it went to the other program.
    bool start(End end) {
        ++starts;
        off = false;
        homed = false;
        told.clear();
        if (loaderGoesBack && mark == Tried) {
            active = 1 - active;
            mark = Fine;
        } else if (mark == New) {
            mark = loaderGoesBack ? Tried : Fine;
        }

        VersionTrial trial(note);
        const Act act = trial.begin(startOf(lastCrashed));
        lastCrashed = false;
        if (act == Act::Store) store(trial);
        if (act == Act::GoBack) {
            ++looks;
            trial.gaveUp();
            store(trial);
            if (off) return true;
            if (slots[1 - active] != 0) {
                active = 1 - active;
                mark = Fine;
                return false;
            }
            trial.stays();
            store(trial);
        }
        if (off) return true;
        if (end == End::CrashBefore || end == End::CutBefore) {
            lastCrashed = end == End::CrashBefore;
            return true;
        }
        if (trial.reached()) store(trial);
        if (off) return true;
        mark = Fine;
        // The page after a crash, and the home that a press on it starts.
        homed = !trial.hasCrashed();
        if ((homed || pressed || isLong(end)) && trial.crashSeen()) store(trial);
        if (off) return true;
        homed = homed || pressed;
        // The page about the other version comes after the home.
        if (homed && trial.undone() != nullptr) {
            told = trial.undone();
            ++shows;
            if (trial.shown()) store(trial);
            if (off) return true;
        }
        lastCrashed = crashes(end);
        if (end == End::Settles && homed && trial.settled()) store(trial);
        return true;
    }

    // The person reads the page after the start and clicks it away.
    void read() {
        VersionTrial trial(note);
        trial.begin(startOf(false));
        if (trial.read()) store(trial);
    }
};

// A device that ran the old version for long.
Device settledDevice(bool goesBack = false) {
    Device device(goesBack);
    device.start(End::Settles);
    TEST_ASSERT_EQUAL_UINT64(kOld, device.note.settled);
    device.writes = 0;
    return device;
}

// Every order of `length` ends, each as one call.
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

// Nobody can press: the OSSM has no button, or a broken one. All that somebody
// can do is to leave the page up for more than ten seconds and switch the
// device off and on. How often, until it moves by itself again? The new
// version ends each of its starts with `end`; the old one works.
int switchedOnUntilItHomes(Device &device, End end) {
    int times = 0;
    for (int starts = 0; starts < 20; ++starts) {
        // After a crash it starts by itself, and so it does to go back.
        if (!device.lastCrashed) ++times;
        while (!device.start(device.running() == kNew ? end : End::CutLate)) {}
        if (device.homed) return times;
    }
    return 99;
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_a_version_that_has_settled_is_not_counted_and_writes_nothing() {
    Device device = settledDevice();
    for (int round = 0; round < 3; ++round)
        for (const End end : kEnds) TEST_ASSERT_TRUE(device.start(end));
    TEST_ASSERT_EQUAL_INT(0, device.writes);
    TEST_ASSERT_EQUAL_INT(0, device.looks);
    TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
}

void test_a_good_version_stays_after_three_writes() {
    for (const bool goesBack : {false, true}) {
        Device device = settledDevice(goesBack);
        device.install(kNew);
        device.start(End::Settles);
        TEST_ASSERT_EQUAL_INT(3, device.writes);
        TEST_ASSERT_TRUE(device.homed);
        for (int i = 0; i < 9; ++i) device.start(kEnds[i % kEndCount]);
        TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
        TEST_ASSERT_EQUAL_INT(3, device.writes);
        TEST_ASSERT_EQUAL_INT(0, device.looks);
    }
}

void test_three_failed_starts_bring_the_old_version_back() {
    for (const End end : {End::CrashBefore, End::CutBefore, End::CrashAfter}) {
        Device device = settledDevice();
        device.install(kNew);
        for (int i = 0; i < 3; ++i) {
            TEST_ASSERT_TRUE(device.start(end));
            TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
            TEST_ASSERT_EQUAL_INT(0, device.looks);
        }
        TEST_ASSERT_FALSE(device.start(end));
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        TEST_ASSERT_EQUAL_INT(1, device.looks);
        // It rests, says so once it has homed, and stays whatever happens.
        TEST_ASSERT_TRUE(device.start(End::CutAfter));
        TEST_ASSERT_FALSE(device.homed);
        device.pressed = true;
        TEST_ASSERT_TRUE(device.start(End::CutAfter));
        TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        device.read();
        const int writes = device.writes;
        for (int i = 0; i < 12; ++i) {
            TEST_ASSERT_TRUE(device.start(kEnds[i % kEndCount]));
            TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
        }
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        TEST_ASSERT_EQUAL_INT(writes, device.writes);
    }
}

// A boot loader that goes back by itself does so after one start.
void test_the_boot_loader_may_be_faster() {
    for (const End end : {End::CrashBefore, End::CutBefore}) {
        Device device = settledDevice(true);
        device.install(kNew);
        device.start(end);
        TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
        device.start(End::CutAfter);
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        TEST_ASSERT_FALSE(device.homed);
        device.pressed = true;
        device.start(End::CutAfter);
        TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        device.read();
        const int writes = device.writes;
        for (int i = 0; i < 12; ++i) device.start(kEnds[i % kEndCount]);
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        TEST_ASSERT_EQUAL_INT(writes, device.writes);
    }
}

void test_a_pulled_plug_after_the_start_does_not_count() {
    for (const bool goesBack : {false, true}) {
        Device device = settledDevice(goesBack);
        device.install(kNew);
        for (int i = 0; i < 20; ++i) {
            TEST_ASSERT_TRUE(device.start(i % 2 ? End::CutAfter : End::RestartAfter));
            TEST_ASSERT_TRUE(device.homed);
        }
        TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
        TEST_ASSERT_EQUAL_UINT8(0, device.note.failed);
    }
}

// A pulled plug between two crashes does not begin the count again: somebody
// who sees a device crash pulls it.
void test_only_settling_ends_the_count() {
    Device device = settledDevice();
    device.install(kNew);
    device.start(End::CrashAfter);
    device.start(End::CutAfter);
    device.start(End::CrashAfter);
    device.start(End::RestartAfter);
    device.start(End::CrashAfter);
    TEST_ASSERT_FALSE(device.start(End::CutAfter));
    TEST_ASSERT_EQUAL_UINT64(kOld, device.running());

    device = settledDevice();
    device.install(kNew);
    device.start(End::CrashAfter);
    device.start(End::CrashAfter);
    device.start(End::CutLate);
    device.start(End::Settles);
    for (int i = 0; i < 9; ++i) TEST_ASSERT_TRUE(device.start(End::CrashAfter));
    TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
}

// The first start moves by itself. After a crash none does, however often the
// power goes, until the page about it has been up for ten seconds. The next
// crash brings the rest back, and no failed start is forgotten.
void test_after_a_crash_it_does_not_move_by_itself() {
    Device device = settledDevice();
    device.install(kNew);
    device.start(End::CrashAfter);
    TEST_ASSERT_TRUE(device.homed);
    for (int i = 0; i < 9; ++i) {
        device.start(i % 2 ? End::CutAfter : End::RestartAfter);
        TEST_ASSERT_FALSE(device.homed);
    }
    const int writes = device.writes;
    device.start(End::CutLate);
    TEST_ASSERT_FALSE(device.homed);
    // Its first start, the first point, and that the crash was seen.
    TEST_ASSERT_EQUAL_INT(writes + 3, device.writes);
    TEST_ASSERT_EQUAL_UINT8(1, device.note.failed);
    device.start(End::CrashLate);
    TEST_ASSERT_TRUE(device.homed);
    device.start(End::CutAfter);
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_EQUAL_UINT8(2, device.note.failed);
    // Two quiet minutes on the page are no proof: it has not homed.
    device.start(End::Settles);
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kOld, device.note.settled);
    device.start(End::Settles);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kNew, device.note.settled);
}

// Whoever presses has seen it, however short the page was up.
void test_a_press_ends_the_rest_for_the_next_start_too() {
    Device device = settledDevice();
    device.install(kNew);
    device.start(End::CrashAfter);
    device.pressed = true;
    device.start(End::CutAfter);
    device.pressed = false;
    device.start(End::CutAfter);
    TEST_ASSERT_TRUE(device.homed);
}

// The version that comes back rests in the same way, whatever ended the starts
// of the other one: nobody asked for the way back. At every start until its
// page has been up for ten seconds, which writes once. A crash of its own rests
// too, as long as it has news to tell.
void test_the_version_that_comes_back_does_not_move_by_itself_either() {
    for (const bool goesBack : {false, true}) {
        for (const End end :
             {End::CrashBefore, End::CutBefore, End::CrashAfter, End::CrashLate}) {
            Device device = settledDevice(goesBack);
            device.install(kNew);
            for (int i = 0; device.running() == kNew && i < 5; ++i) device.start(end);
            const bool bySelf = device.looks == 1;
            TEST_ASSERT_EQUAL(!goesBack || comesThrough(end), bySelf);
            device.start(End::CutAfter);
            TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
            const int writes = device.writes;
            for (int i = 0; i < 12; ++i) {
                if (i > 0) device.start(i % 2 ? End::CutAfter : End::CrashAfter);
                TEST_ASSERT_FALSE(device.homed);
            }
            TEST_ASSERT_EQUAL_INT(writes, device.writes);
            device.start(End::CutLate);
            TEST_ASSERT_FALSE(device.homed);
            TEST_ASSERT_EQUAL_INT(writes + 1, device.writes);
            device.start(End::CrashAfter);
            TEST_ASSERT_TRUE(device.homed);
            TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
            device.start(End::CutLate);
            TEST_ASSERT_FALSE(device.homed);
            device.read();
            for (int i = 0; i < 12; ++i) {
                device.start(kEnds[2 + i % (kEndCount - 2)]);
                TEST_ASSERT_TRUE(device.homed);
                TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
            }
        }
    }
}

// Where nobody can click it away the page would come at every start.
void test_it_is_told_in_three_starts_at_most() {
    for (const End end : {End::CutBefore, End::CrashAfter}) {
        for (const End then : {End::CutAfter, End::RestartAfter, End::CutLate, End::Settles}) {
            Device device = settledDevice();
            device.install(kNew);
            for (int i = 0; i < 4; ++i) device.start(end);
            TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
            device.start(End::CutLate);
            TEST_ASSERT_FALSE(device.homed);
            const int writes = device.writes;
            for (int i = 0; i < 12; ++i) {
                device.start(then);
                TEST_ASSERT_TRUE(device.homed);
                TEST_ASSERT_EQUAL_STRING(i < 3 ? "1.0.2" : "", device.told.c_str());
                TEST_ASSERT_EQUAL_INT(writes + (i < 3 ? i + 1 : 3), device.writes);
            }
            TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        }
    }
}

// The crash is not forgotten when the power goes while the version is being
// sent back, and not when the one before it had not settled either.
void test_a_crash_is_remembered_on_the_way_back() {
    for (const bool afterwards : {false, true}) {
        Device device = settledDevice();
        device.install(kNew);
        for (int i = 0; i < 3; ++i) device.start(End::CrashAfter);
        device.cutAt = device.writes;
        device.cutAfterwards = afterwards;
        TEST_ASSERT_TRUE(device.start(End::CutAfter));
        TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
        for (int i = 0; i < 9; ++i) {
            device.start(device.running() == kNew ? End::CrashAfter : End::CutAfter);
            TEST_ASSERT_FALSE(device.homed);
        }
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
    }
    Device device;
    device.start(End::CutAfter);
    device.install(kNew);
    for (int i = 0; i < 3; ++i) device.start(End::CrashAfter);
    TEST_ASSERT_FALSE(device.start(End::CutAfter));
    for (int i = 0; i < 3; ++i) {
        device.start(End::CutAfter);
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        TEST_ASSERT_FALSE(device.homed);
    }
    device.start(End::CutLate);
    device.start(End::CutAfter);
    TEST_ASSERT_TRUE(device.homed);
}

// The program that was sent back is no longer here (another update broke off
// in its slot): there is no page to read, so nothing waits for one.
void test_a_rest_never_lasts_without_its_page() {
    Device device = settledDevice();
    device.install(kNew);
    for (int i = 0; i < 4; ++i) device.start(End::CrashAfter);
    device.start(End::CutAfter);
    TEST_ASSERT_FALSE(device.homed);
    device.slots[1 - device.active] = 0;
    device.start(End::CutAfter);
    TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
    TEST_ASSERT_TRUE(device.homed);
}

void test_without_another_program_it_goes_on_and_looks_only_once() {
    Device device;
    device.slots[0] = kNew;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_TRUE(device.start(End::CrashAfter));
        TEST_ASSERT_EQUAL(i == 0, device.homed);
    }
    TEST_ASSERT_EQUAL_INT(1, device.looks);
    // Two writes in each of the first four starts.
    TEST_ASSERT_EQUAL_INT(8, device.writes);
    // Once the crash was seen it homes, and the next crash rests again.
    device.start(End::CutLate);
    device.start(End::CrashAfter);
    TEST_ASSERT_TRUE(device.homed);
    device.start(End::CutLate);
    TEST_ASSERT_FALSE(device.homed);
    TEST_ASSERT_EQUAL_INT(1, device.looks);
    device.start(End::Settles);
    TEST_ASSERT_TRUE(device.homed);
    TEST_ASSERT_EQUAL_UINT64(kNew, device.note.settled);
    device.start(End::CrashAfter);
    device.start(End::CutAfter);
    TEST_ASSERT_TRUE(device.homed);
}

// Then nothing was sent back, and a pulled plug alone is no reason to rest.
void test_without_another_program_pulled_plugs_change_nothing() {
    Device device;
    device.slots[0] = kNew;
    for (int i = 0; i < 6; ++i) {
        device.start(End::CutBefore);
        TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
    }
    TEST_ASSERT_EQUAL_INT(1, device.looks);
    device.start(End::CutAfter);
    TEST_ASSERT_TRUE(device.homed);
}

void test_going_back_works_as_often_as_somebody_tries_again() {
    for (const bool goesBack : {false, true}) {
        Device device = settledDevice(goesBack);
        for (int round = 0; round < 4; ++round) {
            // Read or not, the next try has its three starts.
            if (round % 2) device.read();
            device.install(kNew);
            for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(device.start(End::CrashAfter));
            TEST_ASSERT_FALSE(device.start(End::CrashAfter));
            device.pressed = true;
            device.start(End::CutAfter);
            device.pressed = false;
            TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
            TEST_ASSERT_EQUAL_STRING("1.0.2", device.told.c_str());
        }
        // And a repaired one stays.
        device.install(kNext);
        device.start(End::Settles);
        TEST_ASSERT_EQUAL_UINT64(kNext, device.running());
        TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
    }
}

// The version it goes back to can be one that knows nothing of all this: the
// note stays as it is, and the next try has its three starts.
void test_the_old_version_needs_to_know_nothing_of_it() {
    Device device;
    device.install(kNew);
    for (int round = 0; round < 3; ++round) {
        for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(device.start(End::CrashBefore));
        TEST_ASSERT_FALSE(device.start(End::CrashBefore));
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
        device.install(kNew);
    }
}

// The update came before the running version had settled, and fails. Then the
// one before is still the better one, also when it crashes itself.
void test_two_versions_that_crash_do_not_take_turns() {
    for (const bool goesBack : {false, true}) {
        Device device(goesBack);
        device.start(End::CutAfter);
        device.install(kNew);
        int back = 0;
        for (int i = 0; i < 40; ++i) back += device.start(End::CrashAfter) ? 0 : 1;
        TEST_ASSERT_EQUAL_INT(1, back);
        TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
    }
}

// The counting never ends in a version that nobody chose: whatever happens in
// whatever order, the new version runs until its third failed start, and from
// then on the old one does.
void test_every_order_of_starts() {
    for (const bool goesBack : {false, true}) {
        for (const bool cutCounts : {false, true}) {
            everyOrder(6, [&](const std::vector<End> &ends) {
                Device device = settledDevice(goesBack);
                device.cutCounts = cutCounts;
                device.install(kNew);
                int failed = 0;
                bool settled = false;
                bool unseen = false;  // a crash, or that it was sent back
                bool back = false;
                for (size_t i = 0; i < ends.size(); ++i) {
                    const End end = ends[i];
                    const bool goes = !back && !settled && failed >= 3;
                    const bool stayed = device.start(end);
                    TEST_ASSERT_EQUAL(goes, !stayed);
                    if (goes) back = true;
                    TEST_ASSERT_EQUAL_UINT64(back ? kOld : kNew, device.running());
                    if (goes) unseen = true;
                    if (goes) continue;
                    // Nothing is noted any more once a version has settled,
                    // or the one that is back has told its news.
                    const bool noted = back ? device.shows < 3 : !settled;
                    if (comesThrough(end)) {
                        TEST_ASSERT_EQUAL(!unseen, device.homed);
                        if (isLong(end)) unseen = false;
                    }
                    if (noted && crashes(end)) unseen = true;
                    if (back || settled) continue;
                    if (end == End::Settles && device.homed) settled = true;
                    if (crashes(end) || (cutCounts && end == End::CutBefore)) ++failed;
                    // Its first start is the boot loader's to judge.
                    if (goesBack && i == 0 && !comesThrough(end)) back = unseen = true;
                }
                TEST_ASSERT_LESS_OR_EQUAL_INT(1, device.looks);
                TEST_ASSERT_LESS_OR_EQUAL_INT(3, device.shows);
                TEST_ASSERT_LESS_OR_EQUAL_INT(3 * 6 + 1, device.writes);
            });
        }
    }
}

// Whatever came before, in whatever order: an OSSM on which nobody can press
// moves by itself again once it was switched off and on twice, with a version
// that works and with one that crashes at every start until it is sent back.
// The news of that ends by itself too.
void test_nobody_ever_presses() {
    for (const bool goesBack : {false, true}) {
        for (const End later : {End::CutLate, End::CrashBefore, End::CrashAfter, End::CrashLate}) {
            everyOrder(5, [&](const std::vector<End> &ends) {
                Device device = settledDevice(goesBack);
                device.install(kNew);
                for (const End end : ends) device.start(end);
                // One that has settled is not sent back any more.
                if (device.note.settled == kNew && crashes(later)) return;
                TEST_ASSERT_LESS_OR_EQUAL_INT(2, switchedOnUntilItHomes(device, later));
                // And from then on, unless it has crashed again.
                for (int i = 0; i < 4; ++i) {
                    if (device.running() == kNew && crashes(later)) {
                        TEST_ASSERT_LESS_OR_EQUAL_INT(2, switchedOnUntilItHomes(device, later));
                    } else {
                        device.lastCrashed = false;
                        device.start(End::CutAfter);
                        TEST_ASSERT_TRUE(device.homed);
                    }
                }
                TEST_ASSERT_LESS_OR_EQUAL_INT(3, device.shows);
                if (crashes(later)) return;
                TEST_ASSERT_EQUAL_STRING("", device.told.c_str());
            });
        }
    }
}

// The power goes at any one of the writes, before or after it is in flash.
void test_the_power_goes_at_every_write() {
    for (const bool goesBack : {false, true}) {
        for (int cutAt = 0; cutAt < 12; ++cutAt) {
            for (const bool afterwards : {false, true}) {
                // A good version stays.
                Device good = settledDevice(goesBack);
                good.install(kNew);
                good.cutAt = cutAt;
                good.cutAfterwards = afterwards;
                for (int i = 0; i < 4; ++i) good.start(End::CutAfter);
                good.start(End::Settles);
                // Cut in its own first second, that boot loader takes it back.
                const bool inOwnStart = goesBack && (cutAt == 0 || cutAt == 1);
                TEST_ASSERT_EQUAL_UINT64(inOwnStart ? kOld : kNew, good.running());

                // One that crashes is gone in the end, and stays gone.
                Device bad = settledDevice(goesBack);
                bad.install(kNew);
                bad.cutAt = cutAt;
                bad.cutAfterwards = afterwards;
                for (int i = 0; i < 10; ++i) {
                    bad.start(bad.running() == kNew ? End::CrashAfter : End::CutAfter);
                }
                TEST_ASSERT_EQUAL_UINT64(kOld, bad.running());
                Device alone = bad;
                bad.read();
                for (int i = 0; i < 12; ++i) bad.start(kEnds[i % kEndCount]);
                TEST_ASSERT_EQUAL_UINT64(kOld, bad.running());
                // Nobody presses. Cut off at one of its last writes, it rests
                // or tells once more.
                TEST_ASSERT_LESS_OR_EQUAL_INT(3, switchedOnUntilItHomes(alone, End::CutLate));
                for (int i = 0; i < 4; ++i) alone.start(End::CutAfter);
                TEST_ASSERT_TRUE(alone.homed);
                TEST_ASSERT_EQUAL_STRING("", alone.told.c_str());
                TEST_ASSERT_LESS_OR_EQUAL_INT(4, alone.shows);
            }
        }
    }
}

// Without room in the store nothing is counted: a version that works is never
// sent back for it, however often its plug is pulled.
void test_a_full_store_sends_no_good_version_back() {
    for (int from = 0; from < 6; ++from) {
        for (int to = from + 1; to < 40; to += 3) {
            Device device = settledDevice();
            device.install(kNew);
            device.refusedFrom = from;
            device.refusedTo = to;
            for (int i = 0; i < 40; ++i) {
                TEST_ASSERT_TRUE(device.start(i % 5 == 4 ? End::Settles : End::CutAfter));
                TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
            }
        }
    }
    // One that crashes goes back as soon as there is room again, and stays.
    Device device = settledDevice();
    device.install(kNew);
    device.refusedFrom = 0;
    device.refusedTo = 9;
    int back = 0;
    for (int i = 0; i < 40; ++i) back += device.start(End::CrashAfter) ? 0 : 1;
    TEST_ASSERT_EQUAL_INT(1, back);
    TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
}

// A device that sleeps and wakes, and restarts by itself, counts crashes only.
void test_a_device_can_count_crashes_only() {
    Device device = settledDevice();
    device.cutCounts = false;
    device.install(kNew);
    for (int i = 0; i < 20; ++i) TEST_ASSERT_TRUE(device.start(End::CutBefore));
    TEST_ASSERT_EQUAL_UINT64(kNew, device.running());
    device.start(End::CrashBefore);
    device.start(End::CutBefore);
    device.start(End::CrashAfter);
    device.start(End::CrashBefore);
    TEST_ASSERT_FALSE(device.start(End::CutBefore));
    TEST_ASSERT_EQUAL_UINT64(kOld, device.running());
}

// A build without a checksum can't be told from another one.
void test_a_program_without_a_checksum_is_left_alone() {
    Device device;
    device.slots[0] = 0;
    for (int i = 0; i < 12; ++i) {
        TEST_ASSERT_TRUE(device.start(End::CrashAfter));
        TEST_ASSERT_TRUE(device.homed);
    }
    TEST_ASSERT_EQUAL_INT(0, device.writes);
}

// The same version loaded once more, and one that overwrote the version that
// was sent back: neither is told as sent back, and both have their starts.
void test_only_a_version_that_is_still_here_was_sent_back() {
    VersionTrial::Note note;
    note.settled = kOld;
    note.tried = kNew;
    std::strcpy(note.name, "1.0.2");
    VersionTrial trial(note);
    trial.gaveUp();
    note = trial.note();

    VersionTrial again(note);
    TEST_ASSERT_TRUE(again.begin({kNew, kNew, "1.0.2", false, true}) == Act::Store);
    TEST_ASSERT_NULL(again.undone());
    TEST_ASSERT_TRUE(again.reached());

    VersionTrial next(note);
    TEST_ASSERT_TRUE(next.begin({kNext, kOld, "1.0.3", false, true}) == Act::Store);
    TEST_ASSERT_NULL(next.undone());
    TEST_ASSERT_TRUE(next.reached());
}

void test_a_long_version_is_cut_and_a_missing_one_is_empty() {
    VersionTrial trial;
    TEST_ASSERT_TRUE(trial.begin({kNew, kOld, "10.20.300-rc1", false, true}) == Act::Store);
    TEST_ASSERT_EQUAL_STRING("10.20.300-r", trial.note().name);
    VersionTrial other;
    TEST_ASSERT_TRUE(other.begin({kNew, kOld, nullptr, false, true}) == Act::Store);
    TEST_ASSERT_EQUAL_STRING("", other.note().name);
    // What is not known is not told.
    other.gaveUp();
    VersionTrial old(other.note());
    old.begin({kOld, kNew, "1.0.1", false, true});
    TEST_ASSERT_NULL(old.undone());
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_a_version_that_has_settled_is_not_counted_and_writes_nothing);
    RUN_TEST(test_a_good_version_stays_after_three_writes);
    RUN_TEST(test_three_failed_starts_bring_the_old_version_back);
    RUN_TEST(test_the_boot_loader_may_be_faster);
    RUN_TEST(test_a_pulled_plug_after_the_start_does_not_count);
    RUN_TEST(test_only_settling_ends_the_count);
    RUN_TEST(test_after_a_crash_it_does_not_move_by_itself);
    RUN_TEST(test_a_press_ends_the_rest_for_the_next_start_too);
    RUN_TEST(test_the_version_that_comes_back_does_not_move_by_itself_either);
    RUN_TEST(test_it_is_told_in_three_starts_at_most);
    RUN_TEST(test_a_crash_is_remembered_on_the_way_back);
    RUN_TEST(test_a_rest_never_lasts_without_its_page);
    RUN_TEST(test_without_another_program_it_goes_on_and_looks_only_once);
    RUN_TEST(test_without_another_program_pulled_plugs_change_nothing);
    RUN_TEST(test_going_back_works_as_often_as_somebody_tries_again);
    RUN_TEST(test_the_old_version_needs_to_know_nothing_of_it);
    RUN_TEST(test_two_versions_that_crash_do_not_take_turns);
    RUN_TEST(test_every_order_of_starts);
    RUN_TEST(test_nobody_ever_presses);
    RUN_TEST(test_the_power_goes_at_every_write);
    RUN_TEST(test_a_full_store_sends_no_good_version_back);
    RUN_TEST(test_a_device_can_count_crashes_only);
    RUN_TEST(test_a_program_without_a_checksum_is_left_alone);
    RUN_TEST(test_only_a_version_that_is_still_here_was_sent_back);
    RUN_TEST(test_a_long_version_is_cut_and_a_missing_one_is_empty);
    return UNITY_END();
}
