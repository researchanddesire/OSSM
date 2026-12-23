#ifndef OSSM_SESSION_REPORT_H
#define OSSM_SESSION_REPORT_H

#include <math.h>
#include <stdint.h>

// What an OSSM counts of its own session, and when it reports to the dashboard
// (researchanddesire/rad-app#3688). It used to send its position 30 times a
// second and leave the counting to the dashboard, so every message that got
// lost on the way took time, strokes and distance with it. It now counts for
// itself. Every report carries the counts since the session began: a lost one
// costs nothing, and one that arrives twice adds nothing.
//
// Free of hardware includes, see test/test_session_report.
namespace session_report {

// Time between two movements is playing time up to here. A longer pause does
// not count at all. The dashboard uses the same rule for the sessions of older
// firmware (ossm.get_sessions).
constexpr uint32_t kLongestGapMs = 10000;
// The carriage has to come this far, or come back this far, before it counts.
// At rest a servo's position trembles by less.
constexpr float kPlayMm = 0.5f;
// Positions are added up in hundredths of a millimetre: a float would lose
// short moves after a kilometre.
constexpr float kPerMm = 100.0f;

struct Counts {
    uint32_t playingMs = 0;
    uint32_t strokes = 0;          // changes of direction: out and in are two
    uint64_t pathHundredths = 0;   // of a millimetre
};

// Follows the carriage from one look to the next. Looks come every 10 ms: at
// three strokes a second, 30 looks a second cut off up to a tenth of the path.
class Counter {
   public:
    // A session begins with the carriage at `atMm`. How it got there is not
    // part of it.
    void begin(float atMm) {
        counts_ = Counts{};
        direction_ = 0;
        moved_ = false;
        furthest_ = confirmed_ = hundredths(atMm);
    }

    void look(uint32_t nowMs, float atMm) {
        if (isnan(atMm)) return;
        const int32_t at = hundredths(atMm);
        const int32_t play = hundredths(kPlayMm);
        const int32_t step = at - furthest_;
        const int8_t way = step > 0 ? 1 : -1;
        if (step == 0) return;
        // Further in the same direction counts at once. Back again, or away
        // from where the session began, only past the play. The path back
        // then counts from the turning point.
        if (way != direction_ && abs32(step) < play) return;
        if (direction_ != 0 && way != direction_) counts_.strokes++;
        direction_ = way;
        counts_.pathHundredths += static_cast<uint32_t>(abs32(step));
        furthest_ = at;
        if (abs32(at - confirmed_) < play) return;
        confirmed_ = at;
        if (moved_) {
            const uint32_t gap = nowMs - movedAtMs_;
            if (gap <= kLongestGapMs) counts_.playingMs += gap;
        }
        moved_ = true;
        movedAtMs_ = nowMs;
    }

    const Counts &counts() const { return counts_; }
    // Whether the carriage has moved at all, and when it last did.
    bool moved() const { return moved_; }
    uint32_t movedAtMs() const { return movedAtMs_; }

   private:
    static int32_t hundredths(float mm) { return static_cast<int32_t>(lroundf(mm * kPerMm)); }
    static int32_t abs32(int32_t value) { return value < 0 ? -value : value; }

    Counts counts_;
    int8_t direction_ = 0;   // 0 until the carriage has moved
    int32_t furthest_ = 0;   // the furthest it has come in this direction
    int32_t confirmed_ = 0;  // where it last moved for sure: noise is no motion
    bool moved_ = false;
    uint32_t movedAtMs_ = 0;
};

// What the speed curve on a session's page is drawn from.
struct Point {
    uint32_t atMs = 0;
    float positionMm = 0;
    uint8_t speed = 0;
    uint8_t stroke = 0;
    uint8_t sensation = 0;
    uint8_t depth = 0;
    uint8_t pattern = 0;
};

constexpr uint32_t kPointEveryMs = 1000;
// In one report, the newest included.
constexpr uint8_t kMostPoints = 10;
// The dashboard says at sign-in how many seconds lie between two reports.
constexpr uint32_t kDefaultSeconds = 2;
constexpr uint32_t kLongestSeconds = 10;
// An OSSM that stands still in a mode reports this often. Longer than the
// pause that still counts as playing, so the curve leaves the pause out, and
// short enough for a stream overlay, which calls an OSSM gone after 30 s.
constexpr uint32_t kAtRestMs = 12000;

constexpr uint32_t intervalMs(uint32_t askedSeconds) {
    return 1000 * (askedSeconds >= 1 && askedSeconds <= kLongestSeconds ? askedSeconds
                                                                        : kDefaultSeconds);
}

// Which points wait for the next report, and when that is due.
class Journal {
   public:
    enum class Due : uint8_t { Nothing, Point, Report };

    void begin(uint32_t interval) {
        interval_ = interval;
        waiting_ = 0;
        first_ = 0;
        reported_ = false;
    }

    // Asked at least once a second. `moved`: the carriage has moved since the
    // last point. Point means keep() one, Report means send one, with the
    // point of this moment as its newest.
    Due look(uint32_t nowMs, bool moved) const {
        if (!reported_) return Due::Report;
        if (nowMs - lastPointMs_ < kPointEveryMs) return Due::Nothing;
        const uint32_t since = nowMs - lastReportMs_;
        if (moved || waiting_ > 0) {
            if (since >= interval_) return Due::Report;
            return moved ? Due::Point : Due::Nothing;
        }
        return since >= kAtRestMs ? Due::Report : Due::Nothing;
    }

    // While nothing can be sent the oldest points make room: the curve gets a
    // gap there, the counts do not.
    void keep(const Point &point) {
        points_[(first_ + waiting_) % kRoom] = point;
        if (waiting_ < kRoom) waiting_++;
        else first_ = (first_ + 1) % kRoom;
        lastPointMs_ = point.atMs;
    }

    void sent(uint32_t nowMs) {
        reported_ = true;
        waiting_ = 0;
        first_ = 0;
        lastPointMs_ = lastReportMs_ = nowMs;
    }

    uint8_t waiting() const { return waiting_; }
    // 0 is the oldest.
    const Point &point(uint8_t index) const { return points_[(first_ + index) % kRoom]; }

   private:
    static constexpr uint8_t kRoom = kMostPoints - 1;
    Point points_[kRoom];
    uint8_t first_ = 0;
    uint8_t waiting_ = 0;
    bool reported_ = false;
    uint32_t interval_ = 1000 * kDefaultSeconds;
    uint32_t lastPointMs_ = 0;
    uint32_t lastReportMs_ = 0;
};

}  // namespace session_report

#endif  // OSSM_SESSION_REPORT_H
