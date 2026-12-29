#ifndef OSSM_SESSION_REPORT_H
#define OSSM_SESSION_REPORT_H

#include <math.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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
    uint8_t topSpeed = 0;          // the highest Speed, 0 to 100, it moved at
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

    void look(uint32_t nowMs, float atMm, uint8_t speed = 0) {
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
        if (speed > counts_.topSpeed) counts_.topSpeed = speed;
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
// The broker confirms that it has the last report, not that the dashboard got
// it. Where the line between the two is full, everything gets lost for minutes
// at a time. The next report makes up for any other one, and nothing for the
// last. So it goes out this many times, this far apart: for 16 minutes, and
// time without a connection does not count. The dashboard takes it once.
constexpr uint8_t kTimesTold = 33;
constexpr uint32_t kRepeatEveryMs = 30000;

constexpr uint32_t intervalMs(uint32_t askedSeconds) {
    return 1000 * (askedSeconds >= 1 && askedSeconds <= kLongestSeconds ? askedSeconds
                                                                        : kDefaultSeconds);
}

// The points that wait for the next report, and when that is due.
class Journal {
   public:
    void begin(uint32_t interval) {
        *this = Journal{};
        interval_ = interval;
    }

    // Whether the curve needs the point of this moment. `moved`: the carriage
    // has moved since the last one.
    bool wants(uint32_t nowMs, bool moved) const {
        return !kept_ || nowMs - lastPointMs_ >= (moved ? kPointEveryMs : kAtRestMs);
    }

    // While nothing can be sent the oldest points make room: the curve gets a
    // gap there, the counts do not.
    void keep(const Point &point) {
        points_[(first_ + waiting_) % kMostPoints] = point;
        if (waiting_ < kMostPoints) waiting_++;
        else first_ = (first_ + 1) % kMostPoints;
        kept_ = true;
        lastPointMs_ = point.atMs;
    }

    // The first report goes out at once, so that the session exists.
    bool due(uint32_t nowMs) const {
        return waiting_ > 0 && (!reported_ || nowMs - lastReportMs_ >= interval_);
    }

    // A report begun at `nowMs` has gone out, with every point up to the one
    // of `newestMs`. Points kept while it was on its way stay.
    void sent(uint32_t newestMs, uint32_t nowMs) {
        while (waiting_ > 0 && static_cast<int32_t>(points_[first_].atMs - newestMs) <= 0) {
            first_ = (first_ + 1) % kMostPoints;
            waiting_--;
        }
        reported_ = true;
        lastReportMs_ = nowMs;
    }

    uint8_t waiting() const { return waiting_; }
    // 0 is the oldest.
    const Point &point(uint8_t index) const { return points_[(first_ + index) % kMostPoints]; }
    uint32_t lastPointMs() const { return lastPointMs_; }
    // Whether any report of this session has gone out.
    bool reported() const { return reported_; }

   private:
    Point points_[kMostPoints];
    uint8_t first_ = 0;
    uint8_t waiting_ = 0;
    bool kept_ = false;
    bool reported_ = false;
    uint32_t interval_ = 1000 * kDefaultSeconds;
    uint32_t lastPointMs_ = 0;
    uint32_t lastReportMs_ = 0;
};

// What goes into one message.
struct Report {
    char id[37] = "";
    bool last = false;  // the play is over
    uint32_t beganMs = 0;
    uint32_t sentMs = 0;
    Counts counts;
    uint8_t points = 0;
    Point point[kMostPoints];  // the oldest first
};

// One play, from its first moment to its last report.
class Session {
   public:
    void begin(const char *id, uint32_t interval, const Point &point) {
        strncpy(id_, id, sizeof id_ - 1);
        beganMs_ = point.atMs;
        newest_ = point;
        counter_.begin(point.positionMm);
        journal_.begin(interval);
        journal_.keep(point);
    }

    // Every 10 ms.
    void look(const Point &point) {
        newest_ = point;
        counter_.look(point.atMs, point.positionMm, point.speed);
        const bool moved = counter_.moved() &&
                           static_cast<int32_t>(counter_.movedAtMs() - journal_.lastPointMs()) > 0;
        if (journal_.wants(point.atMs, moved)) journal_.keep(point);
    }

    // Nothing is counted from here on. The last report ends with the moment of
    // the last look.
    void end() {
        ended_ = true;
        if (journal_.lastPointMs() != newest_.atMs) journal_.keep(newest_);
    }

    // A mode that was only opened and closed again, without a connection. The
    // dashboard would list it as a session of 0 seconds.
    bool empty() const { return !counter_.moved() && !journal_.reported(); }

    bool due(uint32_t nowMs) const {
        if (!ended_) return journal_.due(nowMs);
        return told_ == 0 || nowMs - toldMs_ >= kRepeatEveryMs;
    }

    void take(uint32_t nowMs, Report &report) const {
        memcpy(report.id, id_, sizeof report.id);
        report.last = ended_;
        report.beganMs = beganMs_;
        report.sentMs = nowMs;
        report.counts = counter_.counts();
        report.points = 0;
        // A play that had no connection at all is reported when it is over.
        // Its last ten seconds are no curve of it.
        if (!ended_ || journal_.reported()) {
            for (uint8_t n = 0; n < journal_.waiting(); n++)
                report.point[report.points++] = journal_.point(n);
        }
        if (report.points == 0) report.point[report.points++] = newest_;
    }

    void sent(const Report &report, uint32_t nowMs) {
        if (!report.last) {
            journal_.sent(report.point[report.points - 1].atMs, nowMs);
            return;
        }
        // The points stay: it goes out again as it is.
        told_++;
        toldMs_ = nowMs;
    }

    // The last report has gone out often enough.
    bool done() const { return told_ >= kTimesTold; }

    bool is(const Report &report) const {
        return beganMs_ == report.beganMs && strcmp(id_, report.id) == 0;
    }

   private:
    char id_[37] = "";
    bool ended_ = false;
    uint8_t told_ = 0;  // how often the last report has gone out
    uint32_t toldMs_ = 0;
    uint32_t beganMs_ = 0;
    Counter counter_;
    Journal journal_;
    Point newest_;
};

// Room for what addToState puts behind the state.
constexpr size_t kReportRoom = 152 + kMostPoints * 48;

// Adds to `out`. Once something does not fit, `length` stays at `room`.
inline void __attribute__((format(printf, 4, 5))) append(char *out, size_t room, size_t &length,
                                                         const char *format, ...) {
    if (length >= room) return;
    va_list values;
    va_start(values, format);
    const int written = vsnprintf(out + length, room - length, format, values);
    va_end(values);
    length = written < 0 || length + written >= room ? room : length + written;
}

// The state's JSON already holds the newest point. This puts the counts and
// the earlier points behind it, in the form the dashboard's function reads
// (rad-app, packages/supabase/functions/ossm-mqtt-telemetry). A report may
// have waited for a connection, so it says how long ago the newest point was
// taken and how long ago the session began. Returns the length, or 0 when it
// does not fit. Without floats: printing one takes more stack than the whole
// report.
inline size_t addToState(char *out, size_t room, const char *state, const Report &report) {
    size_t length = strlen(state);
    if (length == 0 || length >= room || report.points == 0) return 0;
    memcpy(out, state, length);
    length--;  // the closing brace
    const Counts &counts = report.counts;
    append(out, room, length, ",\"ageMs\":%lu,\"counts\":{\"ageMs\":%lu,\"playingMs\":%lu",
           static_cast<unsigned long>(report.sentMs - report.point[report.points - 1].atMs),
           static_cast<unsigned long>(report.sentMs - report.beganMs),
           static_cast<unsigned long>(counts.playingMs));
    append(out, room, length, ",\"strokes\":%lu,\"pathMm\":%lu.%02u,\"topSpeed\":%u}",
           static_cast<unsigned long>(counts.strokes), static_cast<unsigned long>(counts.pathHundredths / 100),
           static_cast<unsigned>(counts.pathHundredths % 100), unsigned{counts.topSpeed});
    for (uint8_t n = 0; n + 1 < report.points; n++) {
        const Point &point = report.point[n];
        const long at = lroundf(point.positionMm * kPerMm);
        const unsigned long size = at < 0 ? -at : at;
        append(out, room, length, "%s[%lu,%s%lu.%02lu,%u,%u,%u,%u,%u]", n == 0 ? ",\"earlier\":[" : ",",
               static_cast<unsigned long>(point.atMs), at < 0 ? "-" : "", size / 100, size % 100,
               unsigned{point.speed}, unsigned{point.stroke}, unsigned{point.sensation}, unsigned{point.depth},
               unsigned{point.pattern});
    }
    append(out, room, length, report.points > 1 ? "]}" : "}");
    return length < room ? length : 0;
}

}  // namespace session_report

#endif  // OSSM_SESSION_REPORT_H
