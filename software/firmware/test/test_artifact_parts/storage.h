#pragma once

#include <unity.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "ArtifactParts.h"

// Our storage and the memory of an OSSM, as measured on 2026-12-24. The first
// 40 pieces of a connection carry up to 1,369 B, the next 40 up to 4,229 B,
// all others up to 16,384 B. An OSSM needs 365 B more than that in one block
// to read a piece, and loses the connection if it does not have them.
class Storage {
  public:
    static constexpr std::uint32_t HEADERS = 1086;  // of one answer

    explicit Storage(std::uint32_t size) : image(size) {
        std::uint32_t next = 1;
        for (auto &byte : image) {
            next = next * 1103515245 + 12345;
            byte = static_cast<unsigned char>(next >> 16);
        }
    }

    // What a test does to one answer.
    struct Fault {
        int status = 206;          // 200: ignores the range
        std::uint32_t skip = 0;    // sends the bytes after the ones asked for
        std::uint32_t total = 0;   // names another size of the image
        std::int64_t length = -1;  // names another length of the answer
        std::int64_t breaks = -1;  // after so many bytes of the image
        bool last = false;         // closes the connection after it
    };
    std::function<void(std::size_t request, Fault &)> fault =
        [](std::size_t, Fault &) {};
    std::function<void()> onPause = [] {};

    std::vector<unsigned char> image;
    std::size_t memory = 6 * 1024;  // the largest free block
    std::size_t idle = 36 * 1024;   // free without a connection
    std::uint32_t answerMs = 45;
    std::uint32_t openMs = 0;    // for a new connection
    std::uint32_t breakMs = 0;   // until a break is noticed
    std::uint32_t trickleMs = 0;  // sends one byte at a time, so far apart

    // What came of it.
    int connections = 0;
    std::vector<firmware::parts::Range> asked;
    std::vector<std::uint32_t> pauses;
    std::size_t largestBlock = 0;

    bool isOpen() const { return open_ && !last_; }
    bool mayOpen() const { return !open_ && idle >= 28 * 1024; }
    std::size_t room() const { return memory; }
    std::uint32_t now() const { return clock_; }
    void close() { open_ = false; }

    firmware::parts::Answer ask(const firmware::parts::Range &range) {
        if (!isOpen()) {
            ++connections;
            open_ = true;
            pieces_ = 0;
            clock_ += openMs;
        } else {
            // The next answer would start in the middle of the last one.
            TEST_ASSERT_EQUAL_UINT32(0, piece_ + left_);
        }
        asked.push_back(range);
        clock_ += answerMs;
        Fault f;
        fault(asked.size(), f);
        last_ = f.last;
        if (f.status <= 0) return {f.status, 0, ""};

        const std::uint32_t size = image.size();
        const bool whole = f.status != 206;
        next_ = whole ? 0 : range.first + f.skip;
        const std::uint32_t length = whole ? size : range.length();
        snprintf(contentRange_, sizeof(contentRange_), "bytes %lu-%lu/%lu",
                 static_cast<unsigned long>(next_),
                 static_cast<unsigned long>(next_ + length - 1),
                 static_cast<unsigned long>(f.total != 0 ? f.total : size));
        left_ = HEADERS + length;
        breaks_ = f.breaks;
        if (!nextPiece()) return {firmware::parts::NO_ANSWER, 0, ""};
        piece_ -= HEADERS;
        return {f.status, f.length >= 0 ? f.length : length,
                whole ? "" : contentRange_};
    }

    int read(unsigned char *bytes, std::size_t size) {
        if (breaks_ == 0) {
            clock_ += breakMs;
            return 0;
        }
        if (piece_ == 0 && !nextPiece()) return -1;
        std::uint32_t count = std::min<std::size_t>(size, piece_);
        if (trickleMs != 0) {
            clock_ += trickleMs;
            count = 1;
        }
        if (breaks_ > 0) {
            count = std::min<std::int64_t>(count, breaks_);
            breaks_ -= count;
        }
        memcpy(bytes, &image[next_], count);
        next_ += count;
        piece_ -= count;
        return count;
    }

    void wait(std::uint32_t ms) { clock_ += ms; }

    void pause(std::uint32_t ms, const firmware::parts::Result &result) {
        TEST_ASSERT_NOT_NULL(result.error);
        pauses.push_back(ms);
        clock_ += ms;
        onPause();
    }

  private:
    bool nextPiece() {
        const std::uint32_t limit =
            pieces_ < 40 ? 1369 : (pieces_ < 80 ? 4229 : 16384);
        ++pieces_;
        piece_ = std::min(left_, limit);
        left_ -= piece_;
        const std::size_t block = piece_ + 365;
        if (block > memory) return false;
        largestBlock = std::max(largestBlock, block);
        return true;
    }

    bool open_ = false;
    bool last_ = false;
    int pieces_ = 0;
    std::uint32_t piece_ = 0;  // bytes of the current piece not yet read
    std::uint32_t left_ = 0;   // bytes of the answer in the pieces after it
    std::uint32_t next_ = 0;   // the image's byte that is read next
    std::int64_t breaks_ = -1;
    std::uint32_t clock_ = 4294960000;  // runs over its end after 7 s
    char contentRange_[48] = "";
};
