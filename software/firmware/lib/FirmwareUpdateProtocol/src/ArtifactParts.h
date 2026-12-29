#pragma once

// An update image is loaded in small parts (HTTP Range), one after the other
// over one connection (researchanddesire/rad-app#3761).
//
// A server encrypts its answer in pieces (TLS records), and a piece has to be
// held in one block of free memory before its first byte can be read. Asked
// for a whole image, our storage sends pieces of 1.4 KB, then of 4.3 KB and,
// from about 220 KB on, of 16 KB. A device in the middle of an update rarely
// has 16 KB free in one block, so updates broke off there. A piece is never
// larger than the answer it belongs to: asked for 4 KB at a time, 5.6 KB in
// one block are enough for the whole image.
//
// No Arduino code in here: test/test_artifact_parts loads whole images through
// it, from a server that cuts its pieces the way our storage does. The
// connection and the flash are each firmware's own: ArtifactInstall.h in the
// Trainer, FirmwareUpdateRuntime.h in the OSSM. This file is the same in both;
// change both together.

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace firmware::parts {

// The size of a part, and what a short memory brings it down to. A firmware
// with more memory may begin with larger ones, because every part costs a
// round trip.
inline std::uint32_t LARGEST = 4096;  // bench only: `part` changes it
constexpr std::uint32_t SMALLEST = 1024;

// So many parts in a row have to arrive before the next may be larger again.
constexpr std::uint32_t GOOD_PARTS = 8;

// In the same block as a part: the answer's headers (1,077 to 1,086 B from our
// storage, 2026-12-24) and what mbedTLS needs around a piece.
constexpr std::size_t HEADER_ROOM = 1536;
constexpr std::size_t TLS_ROOM = 365;

// No piece carries more than this. A longer answer comes in several, and they
// are held one after the other.
constexpr std::size_t LARGEST_PIECE = 16384;

// The block of memory that an answer with `size` bytes of the image needs.
constexpr std::size_t blockFor(std::uint32_t size) {
    return std::min(size + HEADER_ROOM, LARGEST_PIECE) + TLS_ROOM;
}

// The largest part, up to `limit`, whose answer fits into `room` bytes. 0 if
// not even the smallest does.
constexpr std::uint32_t sizeFor(std::size_t room, std::uint32_t limit) {
    for (std::uint32_t size = limit; size >= SMALLEST; size /= 2) {
        if (blockFor(size) <= room) return size;
    }
    return 0;
}

// The largest part that is asked for next, whatever the memory allows.
//
// An answer that the memory could not hold halves it. One that the network
// dropped doesn't: every byte that arrived is kept, so smaller parts would only
// take longer. The two are told apart by the memory left right after the break.
// Two breaks close together count as short memory all the same.
class PartLimit {
  public:
    explicit PartLimit(std::uint32_t largest = LARGEST)
        : largest_(largest), size_(largest) {}

    std::uint32_t size() const { return size_; }

    void arrived() {
        ++inARow_;
        if (size_ == largest_ || inARow_ < toGrow_) return;
        size_ *= 2;
        inARow_ = 0;
    }

    // `held`: the memory could have held the answer.
    void brokeOff(bool held) {
        if (size_ > SMALLEST && (!held || inARow_ < GOOD_PARTS)) {
            size_ /= 2;
            // A size that breaks again and again is tried less and less often.
            toGrow_ = std::max(GOOD_PARTS, 2 * toGrow_);
        }
        inARow_ = 0;
    }

  private:
    std::uint32_t largest_;
    std::uint32_t size_;
    std::uint32_t inARow_ = GOOD_PARTS;  // no break so far
    std::uint32_t toGrow_ = 0;
};

// Bytes `first` to `last` of the image, both included.
struct Range {
    std::uint32_t first;
    std::uint32_t last;
    constexpr std::uint32_t length() const { return last - first + 1; }
};

// The part of up to `size` bytes that follows the first `offset` of `total`.
constexpr Range nextRange(std::uint32_t offset, std::uint32_t size,
                          std::uint32_t total) {
    return {offset, total - offset > size ? offset + size - 1 : total - 1};
}

// The names of an answer's headers come in any case. strcasecmp() would need
// <strings.h>, which on a Mac is the ui library's Strings.h.
inline bool sameText(const char *left, const char *right) {
    for (; *left != '\0' || *right != '\0'; ++left, ++right) {
        if (std::tolower(static_cast<unsigned char>(*left)) !=
            std::tolower(static_cast<unsigned char>(*right))) {
            return false;
        }
    }
    return true;
}

// Instead of an HTTP status.
constexpr int NOT_CONNECTED = 0;
constexpr int NO_ANSWER = -1;  // the request went out, no headers came back

// What comes before the bytes.
struct Answer {
    int status = NOT_CONNECTED;
    std::int64_t length = 0;
    const char *contentRange = "";
};

enum class Verdict {
    Part,     // the bytes that were asked for follow
    Whole,    // the server ignores Range: the whole image follows
    Again,    // another request may do better
    Refused,  // another request would get the same answer
};

inline Verdict judge(const Answer &answer, const Range &range,
                     std::uint32_t total) {
    if (answer.status == 206) {
        char expected[48];
        snprintf(expected, sizeof(expected), "bytes %lu-%lu/%lu",
                 static_cast<unsigned long>(range.first),
                 static_cast<unsigned long>(range.last),
                 static_cast<unsigned long>(total));
        return answer.length == range.length() &&
                       strcmp(answer.contentRange, expected) == 0
                   ? Verdict::Part
                   : Verdict::Again;
    }
    if (answer.status == 200 && range.first == 0) {
        return answer.length == total ? Verdict::Whole : Verdict::Refused;
    }
    switch (answer.status) {
        case NOT_CONNECTED:
        case NO_ANSWER:
        case 200:  // the whole image, but a part of it is here already
        case 408:
        case 425:
        case 429: return Verdict::Again;
        default:
            return answer.status >= 500 ? Verdict::Again : Verdict::Refused;
    }
}

// A download that broke goes on where it broke, over a new connection: TRIES
// in a row without a new byte, 1, 2, 4, 8 and 16 s apart, and LONGEST_MS in
// all. Too little memory to open a connection or to hold a part counts as a
// try, but nothing is sent then.
constexpr int TRIES = 6;
constexpr std::uint32_t FIRST_PAUSE_MS = 1000;
constexpr std::uint32_t LONGEST_MS = 15 * 60 * 1000;

constexpr const char *INCOMPLETE = "artifact download was incomplete";
constexpr const char *LOW_MEMORY = "low-memory: too little for the download";
constexpr const char *TOO_LONG = "artifact download took too long";

// How a download went. `error` is nullptr when the whole image was written.
struct Result {
    const char *error = nullptr;
    int status = NOT_CONNECTED;  // of the last answer
    std::uint32_t bytes = 0;     // written, in order, each of them once
    std::uint32_t requests = 0;
    std::uint32_t failures = 0;
};

enum class Step {
    Done,
    BrokeOff,  // the answer, or before its first byte
    Again,     // no connection, or not the answer that was asked for
    Stop,
};

// Reads the next `left` bytes of an answer and hands them on.
//
// Never inline: its buffer would then lie on the stack below the handshake of
// a new connection, which is the deepest that the update's task ever gets.
template <typename Connection, typename Write>
__attribute__((noinline)) Step readPart(Connection &connection, Write &write,
                                        std::uint32_t left,
                                        std::uint32_t started, Result &result) {
    unsigned char buffer[1024];
    while (left > 0) {
        if (connection.now() - started >= LONGEST_MS) {
            result.error = TOO_LONG;
            return Step::Stop;
        }
        const int read = connection.read(
            buffer, std::min<std::size_t>(left, sizeof(buffer)));
        if (read <= 0) {
            result.error = INCOMPLETE;
            return Step::BrokeOff;
        }
        if (!write(buffer, static_cast<std::size_t>(read))) {
            result.error = "artifact write failed";
            return Step::Stop;
        }
        result.bytes += read;
        left -= read;
    }
    return Step::Done;
}

// One request and its answer.
template <typename Connection, typename Write>
Step loadPart(Connection &connection, Write &write, const Range &range,
              std::uint32_t total, std::uint32_t started, Result &result) {
    const Answer answer = connection.ask(range);
    ++result.requests;
    result.status = answer.status;
    const Verdict verdict = judge(answer, range, total);
    if (verdict == Verdict::Again || verdict == Verdict::Refused) {
        if (answer.status == NO_ANSWER) {
            result.error = INCOMPLETE;
            return Step::BrokeOff;
        }
        result.error = answer.status == NOT_CONNECTED
                           ? "artifact connection failed"
                           : "artifact server gave another answer";
        return verdict == Verdict::Again ? Step::Again : Step::Stop;
    }

    return readPart(connection, write,
                    verdict == Verdict::Whole ? total : range.length(), started,
                    result);
}

// Loads the `total` bytes of an image and hands them to
// write(unsigned char *bytes, std::size_t size), which returns false to stop.
// `largest`: the size of a part, SMALLEST times a power of two.
//
// Connection:
//   bool isOpen()
//   bool mayOpen()              enough memory is free to open one
//   std::size_t room()          the memory that one answer may take
//   Answer ask(const Range &)   sends the request, over the open connection or
//                               a new one, and reads the answer's headers
//   int read(unsigned char *, std::size_t)  the answer's next bytes; 0 or less
//                               when it broke off
//   void close()                also when it isn't open
//   std::uint32_t now()         in milliseconds
//   void pause(std::uint32_t ms, const Result &)  before the next try
template <typename Connection, typename Write>
Result load(Connection &connection, std::uint32_t total, Write &&write,
            std::uint32_t largest = LARGEST) {
    Result result;
    const std::uint32_t started = connection.now();
    PartLimit limit(largest);
    int failedInARow = 0;
    while (result.bytes < total) {
        if (connection.now() - started >= LONGEST_MS) {
            result.error = TOO_LONG;
            return result;
        }
        std::uint32_t size;
        if (connection.isOpen()) {
            size = sizeFor(connection.room(), limit.size());
        } else {
            // What the last connection held has to be free again before the
            // memory for the next one is looked at. How much that one leaves
            // shows once it is open, so its first part is the smallest.
            connection.close();
            size = connection.mayOpen() ? SMALLEST : 0;
        }
        const std::uint32_t before = result.bytes;
        if (size == 0) {
            result.error = LOW_MEMORY;
        } else {
            const Step step =
                loadPart(connection, write, nextRange(result.bytes, size, total),
                         total, started, result);
            if (step == Step::Stop) return result;
            if (step == Step::Done) {
                failedInARow = 0;
                limit.arrived();
                continue;
            }
            // Before the connection gives its memory back.
            if (step == Step::BrokeOff)
                limit.brokeOff(connection.room() >= blockFor(size));
            connection.close();
        }
        ++result.failures;
        if (result.bytes > before) failedInARow = 0;
        if (++failedInARow == TRIES) return result;
        connection.pause(FIRST_PAUSE_MS << (failedInARow - 1), result);
    }
    result.error = nullptr;
    return result;
}

}  // namespace firmware::parts
