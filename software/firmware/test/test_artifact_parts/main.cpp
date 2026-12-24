#include <unity.h>

#include <algorithm>
#include <functional>
#include <string>
#include <vector>

#include "ArtifactParts.h"
#include "storage.h"

using namespace firmware::parts;

namespace {

constexpr std::uint32_t RELEASE = 2191296;  // firmware 1.0.81 for V2

struct Flash {
    std::vector<unsigned char> bytes;
    std::size_t takes = SIZE_MAX;
    bool operator()(unsigned char *data, std::size_t size) {
        if (bytes.size() + size > takes) return false;
        bytes.insert(bytes.end(), data, data + size);
        return true;
    }
};

// What arrived are the image's first bytes, in order and each of them once.
void assertWrote(const Storage &storage, const Flash &flash,
                 const Result &result) {
    TEST_ASSERT_EQUAL_UINT32(result.bytes, flash.bytes.size());
    TEST_ASSERT_TRUE(std::equal(flash.bytes.begin(), flash.bytes.end(),
                                storage.image.begin()));
}

void assertComplete(const Storage &storage, const Flash &flash,
                    const Result &result) {
    TEST_ASSERT_NULL(result.error);
    TEST_ASSERT_EQUAL_UINT32(storage.image.size(), result.bytes);
    assertWrote(storage, flash, result);
}

void assertRange(std::uint32_t first, std::uint32_t last, const Range &range) {
    TEST_ASSERT_EQUAL_UINT32(first, range.first);
    TEST_ASSERT_EQUAL_UINT32(last, range.last);
}

}  // namespace

void setUp() {}
void tearDown() {}

// --- Sizes -------------------------------------------------------------------

void test_the_part_is_as_large_as_the_memory_allows() {
    TEST_ASSERT_EQUAL_UINT32(5997, blockFor(4096));
    TEST_ASSERT_EQUAL_UINT32(4096, sizeFor(40000, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(4096, sizeFor(5997, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(2048, sizeFor(5996, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(2048, sizeFor(3949, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(1024, sizeFor(3948, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(1024, sizeFor(2925, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(0, sizeFor(2924, LARGEST));
    TEST_ASSERT_EQUAL_UINT32(0, sizeFor(0, LARGEST));
}

void test_the_part_is_no_larger_than_its_limit() {
    TEST_ASSERT_EQUAL_UINT32(2048, sizeFor(40000, 2048));
    TEST_ASSERT_EQUAL_UINT32(1024, sizeFor(40000, SMALLEST));
    TEST_ASSERT_EQUAL_UINT32(0, sizeFor(2924, SMALLEST));
}

void test_ranges_follow_each_other() {
    assertRange(0, 1023, nextRange(0, 1024, RELEASE));
    assertRange(1024, 5119, nextRange(1024, 4096, RELEASE));
    TEST_ASSERT_EQUAL_UINT32(4096, nextRange(1024, 4096, RELEASE).length());
}

void test_the_last_range_ends_with_the_image() {
    assertRange(9000, 9999, nextRange(9000, 4096, 10000));
    assertRange(5904, 9999, nextRange(5904, 4096, 10000));
    assertRange(5903, 9998, nextRange(5903, 4096, 10000));
    assertRange(9999, 9999, nextRange(9999, 4096, 10000));
    assertRange(0, 99, nextRange(0, 1024, 100));
    assertRange(UINT32_MAX - 10, UINT32_MAX - 1,
                nextRange(UINT32_MAX - 10, 4096, UINT32_MAX));
}

// --- Answers -----------------------------------------------------------------

void test_a_part_counts_only_with_the_range_and_the_size_asked_for() {
    const Range range{4096, 8191};
    const auto verdict = [&](std::int64_t length, const char *contentRange) {
        return judge({206, length, contentRange}, range, 10000);
    };
    TEST_ASSERT_TRUE(verdict(4096, "bytes 4096-8191/10000") == Verdict::Part);
    TEST_ASSERT_TRUE(verdict(4095, "bytes 4096-8191/10000") == Verdict::Again);
    TEST_ASSERT_TRUE(verdict(0, "bytes 4096-8191/10000") == Verdict::Again);
    TEST_ASSERT_TRUE(verdict(4096, "bytes 4096-8191/10001") == Verdict::Again);
    TEST_ASSERT_TRUE(verdict(4096, "bytes 0-4095/10000") == Verdict::Again);
    TEST_ASSERT_TRUE(verdict(4096, "bytes 4096-8191/*") == Verdict::Again);
    TEST_ASSERT_TRUE(verdict(4096, "") == Verdict::Again);
}

void test_the_whole_image_counts_only_in_place_of_the_first_part() {
    const Range first{0, 1023};
    const Range later{1024, 5119};
    TEST_ASSERT_TRUE(judge({200, 10000, ""}, first, 10000) == Verdict::Whole);
    TEST_ASSERT_TRUE(judge({200, 9999, ""}, first, 10000) == Verdict::Refused);
    TEST_ASSERT_TRUE(judge({200, 0, ""}, first, 10000) == Verdict::Refused);
    TEST_ASSERT_TRUE(judge({200, 10000, ""}, later, 10000) == Verdict::Again);
}

void test_names_of_headers_come_in_any_case() {
    TEST_ASSERT_TRUE(sameText("Content-Range", "content-range"));
    TEST_ASSERT_TRUE(sameText("CLOSE", "close"));
    TEST_ASSERT_TRUE(sameText("", ""));
    TEST_ASSERT_FALSE(sameText("Content-Range", "Content-Rang"));
    TEST_ASSERT_FALSE(sameText("Content", "Content-Range"));
    TEST_ASSERT_FALSE(sameText("Content-Length", "Content-Range"));
}

void test_what_may_pass_is_asked_for_again() {
    const Range range{0, 1023};
    for (int status : {NOT_CONNECTED, NO_ANSWER, 408, 425, 429, 500, 502, 503,
                       504, 520, 522}) {
        TEST_ASSERT_TRUE_MESSAGE(
            judge({status, 0, ""}, range, 10000) == Verdict::Again,
            std::to_string(status).c_str());
    }
    for (int status : {204, 301, 302, 400, 401, 403, 404, 410, 416}) {
        TEST_ASSERT_TRUE_MESSAGE(
            judge({status, 0, ""}, range, 10000) == Verdict::Refused,
            std::to_string(status).c_str());
    }
}

// --- Whole images ------------------------------------------------------------

void test_a_release_loads_over_one_connection_with_6_kb_in_one_block() {
    Storage storage(RELEASE);
    Flash flash;
    const Result result = load(storage, RELEASE, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_INT(1, storage.connections);
    TEST_ASSERT_EQUAL_UINT32(0, result.failures);
    // The first 1 KB, then 4 KB each.
    TEST_ASSERT_EQUAL_UINT32(536, result.requests);
    TEST_ASSERT_EQUAL_UINT32(536, storage.asked.size());
    // One piece holds a part and its headers.
    TEST_ASSERT_EQUAL_UINT32(4096 + Storage::HEADERS + 365, storage.largestBlock);
    TEST_ASSERT_TRUE(storage.largestBlock <= blockFor(LARGEST));
}

// How an OSSM loads its updates up to 1.0.81: the same storage and the same
// memory, but the whole image in one answer.
void test_in_one_answer_the_same_image_breaks_off_in_the_same_memory() {
    Storage storage(RELEASE);
    storage.fault = [](std::size_t, Storage::Fault &f) { f.status = 200; };
    Flash flash;
    const Result result = load(storage, RELEASE, flash);
    TEST_ASSERT_NOT_NULL(result.error);
    assertWrote(storage, flash, result);
    // Where the pieces grow to 16 KB.
    TEST_ASSERT_EQUAL_UINT32(40 * (1369 + 4229) - Storage::HEADERS, result.bytes);
}

void test_a_server_that_ignores_ranges_still_sends_the_whole_image() {
    Storage storage(RELEASE);
    storage.memory = 20 * 1024;
    storage.fault = [](std::size_t, Storage::Fault &f) { f.status = 200; };
    Flash flash;
    const Result result = load(storage, RELEASE, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_UINT32(1, result.requests);
    TEST_ASSERT_EQUAL_UINT32(16384 + 365, storage.largestBlock);
}

void test_images_of_any_size_end_with_their_last_byte() {
    for (std::uint32_t size : {1, 1023, 1024, 1025, 5119, 5120, 5121, 100000}) {
        Storage storage(size);
        Flash flash;
        const Result result = load(storage, size, flash);
        assertComplete(storage, flash, result);
        TEST_ASSERT_EQUAL_UINT32(size - 1, storage.asked.back().last);
    }
}

// --- Memory ------------------------------------------------------------------

void test_parts_get_smaller_with_the_memory_and_larger_again() {
    Storage storage(200000);
    Flash flash;
    const auto write = [&](unsigned char *data, std::size_t size) {
        flash(data, size);
        // Each time between two parts: 1 KB and 9 of 4 KB, then 10 of 2 KB,
        // then 10 of 1 KB.
        if (flash.bytes.size() == 37888) storage.memory = 4000;
        if (flash.bytes.size() == 58368) storage.memory = 3000;
        if (flash.bytes.size() == 68608) storage.memory = 6000;
        return true;
    };
    const Result result = load(storage, 200000, write);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_INT(1, storage.connections);
    TEST_ASSERT_EQUAL_UINT32(0, result.failures);
    TEST_ASSERT_EQUAL_UINT32(4096, storage.asked[9].length());
    TEST_ASSERT_EQUAL_UINT32(2048, storage.asked[10].length());
    TEST_ASSERT_EQUAL_UINT32(1024, storage.asked[20].length());
    TEST_ASSERT_EQUAL_UINT32(4096, storage.asked[30].length());
}

void test_too_little_memory_is_waited_for() {
    Storage storage(100000);
    storage.memory = 2500;  // enough for the first part, not for the next
    storage.onPause = [&] {
        if (storage.pauses.size() == 3) storage.memory = 6000;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_UINT32(3, result.failures);
    // Nothing broke, so it is still the same connection.
    TEST_ASSERT_EQUAL_INT(1, storage.connections);
}

void test_memory_that_stays_too_small_ends_the_download() {
    Storage storage(100000);
    storage.memory = 2500;
    Flash flash;
    const Result result = load(storage, 100000, flash);
    TEST_ASSERT_EQUAL_STRING(LOW_MEMORY, result.error);
    TEST_ASSERT_EQUAL_UINT32(1024, result.bytes);
    TEST_ASSERT_EQUAL_UINT32(TRIES, result.failures);
    assertWrote(storage, flash, result);
}

// --- Broken downloads --------------------------------------------------------

void test_a_broken_part_goes_on_after_its_last_byte() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        if (request == 4) f.breaks = 1500;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_INT(2, storage.connections);
    TEST_ASSERT_EQUAL_UINT32(1, result.failures);
    // 1 KB and two parts of 4 KB arrived, and 1,500 B of the next.
    assertRange(9216, 13311, storage.asked[3]);
    assertRange(10716, 11739, storage.asked[4]);
    // The new connection starts small, and stays below the size that broke.
    TEST_ASSERT_EQUAL_UINT32(2048, storage.asked[5].length());
    TEST_ASSERT_EQUAL_UINT32(1, storage.pauses.size());
    TEST_ASSERT_EQUAL_UINT32(1000, storage.pauses[0]);
}

void test_breaks_that_let_bytes_through_do_not_add_up() {
    Storage storage(60000);
    storage.fault = [](std::size_t, Storage::Fault &f) { f.breaks = 700; };
    Flash flash;
    const Result result = load(storage, 60000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_TRUE(result.failures > 50);
    for (std::uint32_t pause : storage.pauses)
        TEST_ASSERT_EQUAL_UINT32(1000, pause);
}

void test_a_connection_that_the_server_closes_is_opened_again() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        f.last = request == 3;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_INT(2, storage.connections);
    TEST_ASSERT_EQUAL_UINT32(0, result.failures);
    TEST_ASSERT_EQUAL_UINT32(1024, storage.asked[3].length());
    TEST_ASSERT_EQUAL_UINT32(4096, storage.asked[4].length());
}

void test_a_server_that_stays_away_ends_the_download() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        if (request > 4) f.status = NOT_CONNECTED;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    TEST_ASSERT_EQUAL_STRING("artifact connection failed", result.error);
    TEST_ASSERT_EQUAL_UINT32(13312, result.bytes);
    TEST_ASSERT_EQUAL_UINT32(TRIES, result.failures);
    const std::vector<std::uint32_t> expected{1000, 2000, 4000, 8000, 16000};
    TEST_ASSERT_TRUE(storage.pauses == expected);
    assertWrote(storage, flash, result);
}

void test_a_short_outage_does_not_end_the_download() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        if (request > 4 && request < 4 + TRIES) f.status = NOT_CONNECTED;
        if (request == 15) f.status = NO_ANSWER;
        if (request == 16) f.status = 503;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_UINT32(TRIES - 1 + 2, result.failures);
    // Every part that arrives gives all the tries back.
    TEST_ASSERT_EQUAL_UINT32(16000, storage.pauses[TRIES - 2]);
    TEST_ASSERT_EQUAL_UINT32(1000, storage.pauses[TRIES - 1]);
}

void test_a_download_that_crawls_ends_after_15_minutes() {
    Storage storage(RELEASE);
    storage.answerMs = 10000;
    Flash flash;
    const Result result = load(storage, RELEASE, flash);
    TEST_ASSERT_EQUAL_STRING("artifact download took too long", result.error);
    TEST_ASSERT_EQUAL_UINT32(90, result.requests);
    assertWrote(storage, flash, result);
}

// --- Wrong answers -----------------------------------------------------------

void assertNothingUsed(const std::function<void(Storage::Fault &)> &spoil) {
    Storage storage(100000);
    storage.fault = [&](std::size_t request, Storage::Fault &f) {
        if (request > 2) spoil(f);
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    TEST_ASSERT_NOT_NULL(result.error);
    TEST_ASSERT_EQUAL_UINT32(TRIES, result.failures);
    TEST_ASSERT_EQUAL_UINT32(5120, result.bytes);
    assertWrote(storage, flash, result);
}

void test_an_answer_for_an_image_of_another_size_is_not_used() {
    assertNothingUsed([](Storage::Fault &f) { f.total = 100001; });
}

void test_an_answer_with_other_bytes_is_not_used() {
    assertNothingUsed([](Storage::Fault &f) { f.skip = 1; });
}

void test_an_answer_of_another_length_is_not_used() {
    assertNothingUsed([](Storage::Fault &f) { f.length = 4000; });
}

void test_the_whole_image_is_not_used_in_place_of_a_later_part() {
    assertNothingUsed([](Storage::Fault &f) { f.status = 200; });
}

void test_one_wrong_answer_is_asked_for_again() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        if (request == 3) f.skip = 4096;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    assertComplete(storage, flash, result);
    TEST_ASSERT_EQUAL_UINT32(1, result.failures);
    // Nothing broke off, so the parts stay as large as they were.
    TEST_ASSERT_EQUAL_UINT32(4096, storage.asked[4].length());
}

void test_a_refusal_ends_the_download_at_once() {
    Storage storage(100000);
    storage.fault = [](std::size_t request, Storage::Fault &f) {
        if (request == 3) f.status = 404;
    };
    Flash flash;
    const Result result = load(storage, 100000, flash);
    TEST_ASSERT_NOT_NULL(result.error);
    TEST_ASSERT_EQUAL_INT(404, result.status);
    TEST_ASSERT_EQUAL_UINT32(3, result.requests);
    TEST_ASSERT_EQUAL_UINT32(0, storage.pauses.size());
    assertWrote(storage, flash, result);
}

void test_flash_that_takes_no_more_ends_the_download_at_once() {
    Storage storage(100000);
    Flash flash;
    flash.takes = 50000;
    const Result result = load(storage, 100000, flash);
    TEST_ASSERT_EQUAL_STRING("artifact write failed", result.error);
    TEST_ASSERT_EQUAL_UINT32(0, storage.pauses.size());
    assertWrote(storage, flash, result);
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_the_part_is_as_large_as_the_memory_allows);
    RUN_TEST(test_the_part_is_no_larger_than_its_limit);
    RUN_TEST(test_ranges_follow_each_other);
    RUN_TEST(test_the_last_range_ends_with_the_image);
    RUN_TEST(test_a_part_counts_only_with_the_range_and_the_size_asked_for);
    RUN_TEST(test_the_whole_image_counts_only_in_place_of_the_first_part);
    RUN_TEST(test_names_of_headers_come_in_any_case);
    RUN_TEST(test_what_may_pass_is_asked_for_again);
    RUN_TEST(test_a_release_loads_over_one_connection_with_6_kb_in_one_block);
    RUN_TEST(test_in_one_answer_the_same_image_breaks_off_in_the_same_memory);
    RUN_TEST(test_a_server_that_ignores_ranges_still_sends_the_whole_image);
    RUN_TEST(test_images_of_any_size_end_with_their_last_byte);
    RUN_TEST(test_parts_get_smaller_with_the_memory_and_larger_again);
    RUN_TEST(test_too_little_memory_is_waited_for);
    RUN_TEST(test_memory_that_stays_too_small_ends_the_download);
    RUN_TEST(test_a_broken_part_goes_on_after_its_last_byte);
    RUN_TEST(test_breaks_that_let_bytes_through_do_not_add_up);
    RUN_TEST(test_a_connection_that_the_server_closes_is_opened_again);
    RUN_TEST(test_a_server_that_stays_away_ends_the_download);
    RUN_TEST(test_a_short_outage_does_not_end_the_download);
    RUN_TEST(test_a_download_that_crawls_ends_after_15_minutes);
    RUN_TEST(test_an_answer_for_an_image_of_another_size_is_not_used);
    RUN_TEST(test_an_answer_with_other_bytes_is_not_used);
    RUN_TEST(test_an_answer_of_another_length_is_not_used);
    RUN_TEST(test_the_whole_image_is_not_used_in_place_of_a_later_part);
    RUN_TEST(test_one_wrong_answer_is_asked_for_again);
    RUN_TEST(test_a_refusal_ends_the_download_at_once);
    RUN_TEST(test_flash_that_takes_no_more_ends_the_download_at_once);
    return UNITY_END();
}
