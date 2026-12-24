#include <unity.h>

#include <ArduinoJson.h>

#include <cstdint>
#include <cstring>
#include <string>

#include "pairing_answers.h"
#include "pairing_session.h"

using namespace pairing_session;

void setUp() {}
void tearDown() {}

namespace {

constexpr const char *kPairingId = "0b9f3c52-6d1e-4c39-9d6a-2f4f0f6f7a11";

Session codeSession(uint32_t nowMs, uint32_t windowS = 300, const char *code = "ABC234") {
    Session session;
    session.begin();
    session.onStart(StartAnswer::Code, code, windowS, nowMs);
    return session;
}

std::string bleFields(Phase reported, const Session &session, uint32_t nowMs) {
    char buffer[64];
    formatBleFields(buffer, sizeof(buffer), reported, session, nowMs);
    return buffer;
}

// What the firmware makes of an answer's body.
JsonDocument parsed(const char *json) {
    JsonDocument document;
    deserializeJson(document, json);
    return document;
}

}  // namespace

// ─── Where a window may open ───────────────────────────────

void test_reported_phase_is_the_windows_own_or_idle_or_busy() {
    TEST_ASSERT_EQUAL(Phase::Idle, reportedPhase(Place::Free, Phase::Code));
    TEST_ASSERT_EQUAL(Phase::Busy, reportedPhase(Place::Busy, Phase::Code));
    TEST_ASSERT_EQUAL(Phase::Busy, reportedPhase(Place::Busy, Phase::Idle));
    TEST_ASSERT_EQUAL(Phase::Code, reportedPhase(Place::Window, Phase::Code));
    TEST_ASSERT_EQUAL(Phase::Expired, reportedPhase(Place::Window, Phase::Expired));
    // The page is open and its window has not begun yet.
    TEST_ASSERT_EQUAL(Phase::Connecting, reportedPhase(Place::Window, Phase::Idle));
}

void test_a_request_never_interrupts_play() {
    for (const Phase phase : {Phase::Idle, Phase::Connecting, Phase::Code, Phase::Paired,
                              Phase::Failed, Phase::Expired}) {
        TEST_ASSERT_EQUAL(OpenAction::RefuseBusy, decideOpen(Place::Busy, phase));
    }
}

void test_a_request_opens_a_window_from_the_menu_and_after_one_has_ended() {
    TEST_ASSERT_EQUAL(OpenAction::Open, decideOpen(Place::Free, Phase::Idle));
    // Left behind by an earlier window.
    TEST_ASSERT_EQUAL(OpenAction::Open, decideOpen(Place::Free, Phase::Code));
    TEST_ASSERT_EQUAL(OpenAction::Open, decideOpen(Place::Window, Phase::Failed));
    TEST_ASSERT_EQUAL(OpenAction::Open, decideOpen(Place::Window, Phase::Expired));
    TEST_ASSERT_EQUAL(OpenAction::Open, decideOpen(Place::Window, Phase::Paired));
}

void test_a_request_leaves_an_open_window_alone() {
    // A second request must not throw away the code somebody is typing.
    TEST_ASSERT_EQUAL(OpenAction::AlreadyOpen, decideOpen(Place::Window, Phase::Idle));
    TEST_ASSERT_EQUAL(OpenAction::AlreadyOpen, decideOpen(Place::Window, Phase::Connecting));
    TEST_ASSERT_EQUAL(OpenAction::AlreadyOpen, decideOpen(Place::Window, Phase::Code));
}

void test_one_letter_requests() {
    TEST_ASSERT_EQUAL(BleRequest::Open, parseBleRequest("P", 1));
    TEST_ASSERT_EQUAL(BleRequest::Check, parseBleRequest("C", 1));
    TEST_ASSERT_EQUAL(BleRequest::Leave, parseBleRequest("X", 1));
    TEST_ASSERT_EQUAL(BleRequest::None, parseBleRequest("p", 1));
    TEST_ASSERT_EQUAL(BleRequest::None, parseBleRequest("PX", 2));
    TEST_ASSERT_EQUAL(BleRequest::None, parseBleRequest("9;ssid;password", 15));
    TEST_ASSERT_EQUAL(BleRequest::None, parseBleRequest("", 0));
    TEST_ASSERT_EQUAL(BleRequest::None, parseBleRequest(nullptr, 1));
}

// ─── What the dashboard answers ────────────────────────────

void test_answers_to_the_opening_request() {
    TEST_ASSERT_EQUAL(StartAnswer::Code, startAnswerFrom(200, nullptr, false, "ABC234", "id"));
    TEST_ASSERT_EQUAL(StartAnswer::RateLimited, startAnswerFrom(429, nullptr, false, nullptr, nullptr));
    TEST_ASSERT_EQUAL(StartAnswer::Refused, startAnswerFrom(403, "refused", false, nullptr, nullptr));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(403, nullptr, false, nullptr, nullptr));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(500, nullptr, false, "ABC234", "id"));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(0, nullptr, false, "ABC234", "id"));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(200, nullptr, false, "bad;code", "id"));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(200, nullptr, false, "ABC234", ""));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(200, nullptr, false, "ABC234", nullptr));
    TEST_ASSERT_EQUAL(StartAnswer::Error, startAnswerFrom(200, nullptr, false, "ABC234",
                                                          std::string(200, 'a').c_str()));
}

// An OSSM that has an owner gets no code, so the owner is read first. 1.0.79
// to 1.0.81 looked at the code first and said "Pairing Failed" on every OSSM
// that was already paired.
void test_the_owner_is_read_before_the_code() {
    TEST_ASSERT_EQUAL(StartAnswer::AlreadyPaired, startAnswerFrom(200, nullptr, true, "", ""));
    TEST_ASSERT_EQUAL(StartAnswer::AlreadyPaired, startAnswerFrom(200, nullptr, true, nullptr, nullptr));

    // The answer that a paired OSSM on those versions received, as it was.
    const JsonDocument body = parsed(R"({ "pairingCode": "", "isPaired": true })");
    const auto signIn = pairing_answers::signIn(body.as<JsonVariantConst>());
    TEST_ASSERT_TRUE(signIn.understood);
    TEST_ASSERT_TRUE(signIn.isPaired);
    TEST_ASSERT_EQUAL(StartAnswer::AlreadyPaired,
                      pairing_answers::start(200, body.as<JsonVariantConst>()).answer);
}

void test_the_sign_in_reads_the_owner_from_every_form_of_the_answer() {
    struct Case { const char *json; bool understood; bool isPaired; };
    const Case cases[] = {
        {R"({"pairingCode":"PAIRED","isPaired":true})", true, true},
        {R"({"isPaired":true,"mqtt":{"username":"u","password":"p"}})", true, true},
        {R"({"pairingCode":"A3F9XC","isPaired":false})", true, false},
        // Not the route's answer: nothing is learned from it.
        {R"({"pairingCode":"A3F9XC"})", false, false},
        {R"({"isPaired":"yes"})", false, false},
        {R"([])", false, false},
        {R"(<html>Sign in to this network</html>)", false, false},
        {"", false, false},
    };
    for (const auto &c : cases) {
        const JsonDocument body = parsed(c.json);
        const auto signIn = pairing_answers::signIn(body.as<JsonVariantConst>());
        TEST_ASSERT_EQUAL_MESSAGE(c.understood, signIn.understood, c.json);
        TEST_ASSERT_EQUAL_MESSAGE(c.isPaired, signIn.isPaired, c.json);
    }
}

void test_reads_a_window_from_the_answer() {
    const std::string json = std::string(R"({"isPaired":false,"pairingId":")") + kPairingId +
                             R"(","code":"K7Q2MN","expiresIn":300})";
    const JsonDocument body = parsed(json.c_str());
    const auto start = pairing_answers::start(200, body.as<JsonVariantConst>());
    TEST_ASSERT_EQUAL(StartAnswer::Code, start.answer);
    TEST_ASSERT_EQUAL_STRING("K7Q2MN", start.code);
    TEST_ASSERT_EQUAL_STRING(kPairingId, start.pairingId);
    TEST_ASSERT_EQUAL_UINT32(300, start.expiresInS);

    const JsonDocument refused = parsed(R"({"status":"refused"})");
    TEST_ASSERT_EQUAL(StartAnswer::Refused,
                      pairing_answers::start(403, refused.as<JsonVariantConst>()).answer);
    const JsonDocument page = parsed("<html></html>");
    TEST_ASSERT_EQUAL(StartAnswer::Error,
                      pairing_answers::start(200, page.as<JsonVariantConst>()).answer);
}

void test_answers_to_a_question() {
    TEST_ASSERT_EQUAL(PollAnswer::Paired, pollAnswerFrom(200, "paired"));
    TEST_ASSERT_EQUAL(PollAnswer::Waiting, pollAnswerFrom(418, "waiting"));
    TEST_ASSERT_EQUAL(PollAnswer::Expired, pollAnswerFrom(410, "expired"));
    TEST_ASSERT_EQUAL(PollAnswer::Replaced, pollAnswerFrom(410, "replaced"));
    TEST_ASSERT_EQUAL(PollAnswer::Refused, pollAnswerFrom(403, "refused"));
    TEST_ASSERT_EQUAL(PollAnswer::RateLimited, pollAnswerFrom(429, nullptr));
    // The dashboard has no such OSSM any more: nobody can claim the code.
    TEST_ASSERT_EQUAL(PollAnswer::Expired, pollAnswerFrom(404, "unknown"));
}

// A page from anything in between is no answer: the question is asked again
// and the window ends by its own clock.
void test_a_question_counts_only_answers_of_the_route_itself() {
    for (const int status : {0, 200, 301, 403, 404, 410, 418, 500, 503}) {
        TEST_ASSERT_EQUAL(PollAnswer::Error, pollAnswerFrom(status, nullptr));
        TEST_ASSERT_EQUAL(PollAnswer::Error, pollAnswerFrom(status, ""));
        TEST_ASSERT_EQUAL(PollAnswer::Error, pollAnswerFrom(status, "DEPLOYMENT_NOT_FOUND"));
    }
    const JsonDocument waiting = parsed(R"({"status":"waiting","expiresIn":120})");
    TEST_ASSERT_EQUAL(PollAnswer::Waiting,
                      pairing_answers::poll(418, waiting.as<JsonVariantConst>()));
    const JsonDocument number = parsed(R"({"status":200})");
    TEST_ASSERT_EQUAL(PollAnswer::Error, pairing_answers::poll(200, number.as<JsonVariantConst>()));
}

// ─── The window ────────────────────────────────────────────

void test_window_asks_every_five_seconds_until_paired() {
    Session session = codeSession(1000);
    TEST_ASSERT_EQUAL(Phase::Code, session.phase());
    TEST_ASSERT_EQUAL_STRING("ABC234", session.code());
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(1000));
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(5999));
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(6000));

    session.onPoll(PollAnswer::Waiting, 7000);
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(11999));
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(12000));

    session.onPoll(PollAnswer::Paired, 12500);
    TEST_ASSERT_EQUAL(Phase::Paired, session.phase());
    TEST_ASSERT_FALSE(session.alreadyPaired());
    TEST_ASSERT_EQUAL_STRING("", session.code());
    TEST_ASSERT_EQUAL(Session::Step::Done, session.step(13000));
}

void test_an_app_that_claimed_the_code_makes_it_ask_at_once() {
    Session idle;
    TEST_ASSERT_FALSE(idle.requestCheck());

    Session session = codeSession(0);
    TEST_ASSERT_TRUE(session.requestCheck());
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(100));
    session.pollBegins();
    session.onPoll(PollAnswer::Waiting, 200);
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(300));
}

void test_a_check_requested_during_a_question_leads_to_another_one() {
    Session session = codeSession(0);
    session.pollBegins();
    TEST_ASSERT_TRUE(session.requestCheck());  // the claim came after the question left
    session.onPoll(PollAnswer::Waiting, 5400);
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(5400));

    // Unless the dashboard has asked for quiet.
    session.pollBegins();
    session.requestCheck();
    session.onPoll(PollAnswer::RateLimited, 6000);
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(6000));
}

void test_window_expires_and_stops() {
    Session session = codeSession(0, 300);
    TEST_ASSERT_EQUAL_UINT32(300, session.secondsLeft(0));
    TEST_ASSERT_EQUAL_UINT32(1, session.secondsLeft(299001));
    TEST_ASSERT_EQUAL(Session::Step::Expire, session.step(300000));
    // Its end comes before a requested check.
    session.requestCheck();
    TEST_ASSERT_EQUAL(Session::Step::Expire, session.step(300000));
    session.expire();
    TEST_ASSERT_EQUAL(Phase::Expired, session.phase());
    TEST_ASSERT_EQUAL_STRING("", session.code());
    TEST_ASSERT_EQUAL_UINT32(0, session.secondsLeft(300000));
    TEST_ASSERT_EQUAL(Session::Step::Done, session.step(400000));
}

// A code typed in the last seconds: the window asks once more before it says
// that the code has expired.
void test_a_claim_in_the_last_second_still_counts() {
    Session session = codeSession(0, 300);
    TEST_ASSERT_EQUAL(Session::Step::Expire, session.step(300100));
    session.onPoll(PollAnswer::Paired, 300400);
    session.expire();
    TEST_ASSERT_EQUAL(Phase::Paired, session.phase());
}

// The time is up and the last question got no answer, for example because
// Wi-Fi had gone. Somebody may have used the code, so the page must not say
// that nobody did.
void test_without_a_last_answer_the_window_says_why_instead_of_expired() {
    struct Case { PollAnswer answer; bool wifiUp; bool hadRoom; Failure why; };
    for (const Case c : {Case{PollAnswer::Error, false, true, Failure::Wifi},
                         Case{PollAnswer::Error, false, false, Failure::Wifi},
                         Case{PollAnswer::Error, true, false, Failure::LowMemory},
                         Case{PollAnswer::Error, true, true, Failure::Server},
                         Case{PollAnswer::RateLimited, true, true, Failure::RateLimited}}) {
        Session session = codeSession(0, 300);
        session.onPoll(c.answer, 300400);
        session.expire(unansweredBecause(c.answer, c.wifiUp, c.hadRoom));
        TEST_ASSERT_EQUAL(Phase::Failed, session.phase());
        TEST_ASSERT_EQUAL(c.why, session.failure());
        TEST_ASSERT_EQUAL_STRING("", session.code());
        TEST_ASSERT_EQUAL(Session::Step::Done, session.step(300500));
    }
}

void test_a_last_answer_ends_the_window_as_it_says() {
    struct Case { PollAnswer answer; Phase end; };
    for (const Case c : {Case{PollAnswer::Waiting, Phase::Expired},
                         Case{PollAnswer::Expired, Phase::Expired},
                         Case{PollAnswer::Paired, Phase::Paired},
                         Case{PollAnswer::Replaced, Phase::Failed}}) {
        // Wi-Fi may be gone again a moment after the answer.
        const Failure unanswered = unansweredBecause(c.answer, false, true);
        TEST_ASSERT_EQUAL(Failure::None, unanswered);
        Session session = codeSession(0, 300);
        session.onPoll(c.answer, 300400);
        session.expire(unanswered);
        TEST_ASSERT_EQUAL(c.end, session.phase());
    }
}

void test_the_dashboard_can_end_a_window() {
    Session expired = codeSession(0);
    expired.onPoll(PollAnswer::Expired, 5000);
    TEST_ASSERT_EQUAL(Phase::Expired, expired.phase());

    Session replaced = codeSession(0);
    replaced.onPoll(PollAnswer::Replaced, 5000);
    TEST_ASSERT_EQUAL(Phase::Failed, replaced.phase());
    TEST_ASSERT_EQUAL(Failure::Replaced, replaced.failure());
    TEST_ASSERT_EQUAL_STRING("", replaced.code());

    Session refused = codeSession(0);
    refused.onPoll(PollAnswer::Refused, 5000);
    TEST_ASSERT_EQUAL(Phase::Failed, refused.phase());
    TEST_ASSERT_EQUAL(Failure::Refused, refused.failure());
}

void test_failed_questions_keep_the_window_and_rate_limits_slow_it() {
    Session session = codeSession(0);
    session.onPoll(PollAnswer::Error, 5000);
    TEST_ASSERT_EQUAL(Phase::Code, session.phase());
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(10000));

    session.onPoll(PollAnswer::RateLimited, 10000);
    TEST_ASSERT_EQUAL(Phase::Code, session.phase());
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(39999));
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(40000));
}

void test_a_window_that_does_not_open() {
    struct Case { StartAnswer answer; Failure failure; };
    for (const Case c : {Case{StartAnswer::RateLimited, Failure::RateLimited},
                         Case{StartAnswer::Refused, Failure::Refused},
                         Case{StartAnswer::Error, Failure::Server}}) {
        Session session;
        session.begin();
        session.onStart(c.answer, nullptr, 0, 0);
        TEST_ASSERT_EQUAL(Phase::Failed, session.phase());
        TEST_ASSERT_EQUAL(c.failure, session.failure());
        TEST_ASSERT_EQUAL(Session::Step::Done, session.step(0));
    }

    Session already;
    already.begin();
    already.onStart(StartAnswer::AlreadyPaired, nullptr, 0, 0);
    TEST_ASSERT_EQUAL(Phase::Paired, already.phase());
    TEST_ASSERT_TRUE(already.alreadyPaired());
}

void test_window_length_has_a_default_and_a_cap() {
    TEST_ASSERT_EQUAL_UINT32(kDefaultWindowS, codeSession(0, 0).secondsLeft(0));
    TEST_ASSERT_EQUAL_UINT32(kMaxWindowS, codeSession(0, 100000).secondsLeft(0));
    TEST_ASSERT_EQUAL_UINT32(120, codeSession(0, 120).secondsLeft(0));
}

void test_window_survives_the_wrap_of_the_clock() {
    const uint32_t start = 0xFFFFF000u;  // 4 s before millis() starts again at 0
    Session session = codeSession(start, 300);
    TEST_ASSERT_EQUAL(Session::Step::Wait, session.step(start + 1000));
    TEST_ASSERT_EQUAL(Session::Step::Poll, session.step(start + 5000));
    TEST_ASSERT_EQUAL_UINT32(295, session.secondsLeft(start + 5000));
    TEST_ASSERT_EQUAL(Session::Step::Expire, session.step(start + 300000));
}

void test_answers_after_the_end_change_nothing() {
    Session session = codeSession(0);
    session.expire();
    session.onPoll(PollAnswer::Paired, 1000);
    TEST_ASSERT_EQUAL(Phase::Expired, session.phase());
    session.onStart(StartAnswer::Code, "ZZZ999", 300, 1000);
    TEST_ASSERT_EQUAL(Phase::Expired, session.phase());
}

void test_a_retry_starts_a_fresh_window() {
    Session session = codeSession(0);
    session.onPoll(PollAnswer::Replaced, 1000);
    session.begin();
    TEST_ASSERT_EQUAL(Phase::Connecting, session.phase());
    TEST_ASSERT_EQUAL(Failure::None, session.failure());
    session.onStart(StartAnswer::Code, "NEW234", 300, 2000);
    TEST_ASSERT_EQUAL_STRING("NEW234", session.code());
}

void test_the_longest_code_fits() {
    const Session session = codeSession(0, 300, "ABCDEFGH2345");
    TEST_ASSERT_EQUAL_STRING("ABCDEFGH2345", session.code());
}

// ─── One task for all windows ──────────────────────────────

void test_a_window_gets_a_task_and_the_task_ends_with_it() {
    Worker worker;
    TEST_ASSERT_TRUE(worker.open());
    const uint32_t window = worker.newest();
    TEST_ASSERT_TRUE(worker.isNewest(window));
    TEST_ASSERT_TRUE(worker.running());
    TEST_ASSERT_FALSE(worker.goesOnAfter(window));
    TEST_ASSERT_FALSE(worker.running());
    TEST_ASSERT_TRUE(worker.open());
}

void test_a_window_opened_during_a_hanging_request_is_taken_over() {
    Worker worker;
    TEST_ASSERT_TRUE(worker.open());
    const uint32_t first = worker.newest();
    // Left and opened again while the first request still hangs, twice.
    TEST_ASSERT_FALSE(worker.open());
    TEST_ASSERT_FALSE(worker.open());
    TEST_ASSERT_FALSE(worker.isNewest(first));  // its answer is dropped
    TEST_ASSERT_TRUE(worker.goesOnAfter(first));
    const uint32_t last = worker.newest();
    TEST_ASSERT_TRUE(worker.isNewest(last));
    TEST_ASSERT_FALSE(worker.goesOnAfter(last));
    TEST_ASSERT_FALSE(worker.running());
}

void test_a_task_that_could_not_be_created_leaves_room_for_the_next() {
    Worker worker;
    TEST_ASSERT_TRUE(worker.open());
    worker.notCreated();
    TEST_ASSERT_FALSE(worker.running());
    TEST_ASSERT_TRUE(worker.open());
}

// ─── What the app and the screen see ───────────────────────

void test_ble_fields() {
    Session session = codeSession(0, 300);
    TEST_ASSERT_EQUAL_STRING(";code;ABC234;295", bleFields(Phase::Code, session, 5000).c_str());
    TEST_ASSERT_EQUAL_STRING(";idle;;0", bleFields(Phase::Idle, session, 5000).c_str());
    TEST_ASSERT_EQUAL_STRING(";busy;;0", bleFields(Phase::Busy, session, 5000).c_str());

    Session failed;
    failed.begin();
    failed.fail(Failure::Wifi);
    TEST_ASSERT_EQUAL_STRING(";failed;wifi;0", bleFields(Phase::Failed, failed, 0).c_str());
    failed.fail(Failure::LowMemory);
    TEST_ASSERT_EQUAL_STRING(";failed;low-memory;0", bleFields(Phase::Failed, failed, 0).c_str());
    failed.fail(Failure::Refused);
    TEST_ASSERT_EQUAL_STRING(";failed;refused;0", bleFields(Phase::Failed, failed, 0).c_str());
    failed.fail(Failure::Storage);
    TEST_ASSERT_EQUAL_STRING(";failed;storage;0", bleFields(Phase::Failed, failed, 0).c_str());

    Session already;
    already.begin();
    already.onStart(StartAnswer::AlreadyPaired, nullptr, 0, 0);
    TEST_ASSERT_EQUAL_STRING(";paired;already;0", bleFields(Phase::Paired, already, 0).c_str());

    Session claimed = codeSession(0);
    claimed.onPoll(PollAnswer::Paired, 0);
    TEST_ASSERT_EQUAL_STRING(";paired;;0", bleFields(Phase::Paired, claimed, 0).c_str());

    Session connecting;
    connecting.begin();
    TEST_ASSERT_EQUAL_STRING(";connecting;;0", bleFields(Phase::Connecting, connecting, 0).c_str());
}

void test_ble_fields_are_cut_safely() {
    Session session = codeSession(0);
    char tiny[6];
    const size_t written = formatBleFields(tiny, sizeof(tiny), Phase::Code, session, 0);
    TEST_ASSERT_EQUAL_size_t(5, written);
    TEST_ASSERT_EQUAL_STRING(";code", tiny);
    TEST_ASSERT_EQUAL_size_t(0, formatBleFields(nullptr, 10, Phase::Code, session, 0));
}

void test_error_codes_for_the_screen_and_the_remote() {
    // The three a RADR already knows.
    TEST_ASSERT_EQUAL_STRING("wifi", networkErrorCode(Phase::Failed, Failure::Wifi));
    TEST_ASSERT_EQUAL_STRING("low-memory", networkErrorCode(Phase::Failed, Failure::LowMemory));
    TEST_ASSERT_EQUAL_STRING("pairing-failed", networkErrorCode(Phase::Failed, Failure::Server));

    TEST_ASSERT_EQUAL_STRING("rate-limited", networkErrorCode(Phase::Failed, Failure::RateLimited));
    TEST_ASSERT_EQUAL_STRING("replaced", networkErrorCode(Phase::Failed, Failure::Replaced));
    TEST_ASSERT_EQUAL_STRING("refused", networkErrorCode(Phase::Failed, Failure::Refused));
    TEST_ASSERT_EQUAL_STRING("storage", networkErrorCode(Phase::Failed, Failure::Storage));
    TEST_ASSERT_EQUAL_STRING("expired", networkErrorCode(Phase::Expired, Failure::None));
}

void test_countdown() {
    char text[8];
    formatCountdown(text, sizeof(text), 300);
    TEST_ASSERT_EQUAL_STRING("5:00", text);
    formatCountdown(text, sizeof(text), 61);
    TEST_ASSERT_EQUAL_STRING("1:01", text);
    formatCountdown(text, sizeof(text), 9);
    TEST_ASSERT_EQUAL_STRING("0:09", text);
}

// ─── The kept answer ───────────────────────────────────────

void test_play_is_reported_unless_the_dashboard_said_there_is_no_owner() {
    OwnerMemory owner;
    TEST_ASSERT_TRUE(owner.mayHaveOwner());  // it has never had an answer
    owner.answered(false);
    TEST_ASSERT_FALSE(owner.mayHaveOwner());
    owner.answered(true);
    TEST_ASSERT_TRUE(owner.mayHaveOwner());
}

// Somebody can use a code until it runs out, also after its page was left and
// after the sign-in of this start has answered "not paired".
void test_a_code_that_is_out_may_bring_an_owner() {
    OwnerMemory owner;
    owner.codeIsOut(true);
    owner.answered(false);  // the window's answer that brought it
    TEST_ASSERT_TRUE(owner.mayHaveOwner());
    owner.answered(false);  // the sign-in
    TEST_ASSERT_TRUE(owner.mayHaveOwner());

    owner.codeIsOut(false);  // it ran out, and nobody had used it
    TEST_ASSERT_FALSE(owner.mayHaveOwner());

    // Settled by an owner, also when that one has unpaired since.
    owner.codeIsOut(true);
    owner.answered(true);
    owner.answered(false);
    TEST_ASSERT_FALSE(owner.mayHaveOwner());
}

// The power went off between a claim and the next question. The start after it
// must not take "not paired" for an answer, not even when its sign-in fails.
void test_a_code_that_is_out_is_remembered_over_a_restart() {
    OwnerMemory restarted;
    TEST_ASSERT_TRUE(restarted.restore(false, true));
    TEST_ASSERT_EQUAL(Stored::Unpaired, restarted.stored());
    TEST_ASSERT_TRUE(restarted.mayHaveOwner());
    TEST_ASSERT_TRUE(restarted.answered(true));  // the owner is news
    TEST_ASSERT_TRUE(restarted.mayHaveOwner());

    // An owner settled it before the restart.
    OwnerMemory paired;
    paired.restore(true, true);
    paired.answered(false);
    TEST_ASSERT_FALSE(paired.mayHaveOwner());
}

void test_an_answer_of_this_start_beats_the_one_kept_from_the_last() {
    OwnerMemory started;
    TEST_ASSERT_TRUE(started.restore(false, false));
    TEST_ASSERT_EQUAL(Stored::Unpaired, started.stored());
    TEST_ASSERT_FALSE(started.mayHaveOwner());

    OwnerMemory quicker;
    quicker.answered(true);  // the pairing page, before the sign-in was scheduled
    TEST_ASSERT_FALSE(quicker.restore(false, true));
    TEST_ASSERT_EQUAL(Stored::Paired, quicker.stored());
    quicker.answered(false);
    TEST_ASSERT_FALSE(quicker.mayHaveOwner());  // nothing of the old code
}

void test_an_owner_is_new_only_once() {
    OwnerMemory owner;
    TEST_ASSERT_TRUE(owner.answered(true));
    TEST_ASSERT_FALSE(owner.answered(true));
    TEST_ASSERT_FALSE(owner.answered(false));
    TEST_ASSERT_TRUE(owner.answered(true));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_reported_phase_is_the_windows_own_or_idle_or_busy);
    RUN_TEST(test_a_request_never_interrupts_play);
    RUN_TEST(test_a_request_opens_a_window_from_the_menu_and_after_one_has_ended);
    RUN_TEST(test_a_request_leaves_an_open_window_alone);
    RUN_TEST(test_one_letter_requests);
    RUN_TEST(test_answers_to_the_opening_request);
    RUN_TEST(test_the_owner_is_read_before_the_code);
    RUN_TEST(test_the_sign_in_reads_the_owner_from_every_form_of_the_answer);
    RUN_TEST(test_reads_a_window_from_the_answer);
    RUN_TEST(test_answers_to_a_question);
    RUN_TEST(test_a_question_counts_only_answers_of_the_route_itself);
    RUN_TEST(test_window_asks_every_five_seconds_until_paired);
    RUN_TEST(test_an_app_that_claimed_the_code_makes_it_ask_at_once);
    RUN_TEST(test_a_check_requested_during_a_question_leads_to_another_one);
    RUN_TEST(test_window_expires_and_stops);
    RUN_TEST(test_a_claim_in_the_last_second_still_counts);
    RUN_TEST(test_without_a_last_answer_the_window_says_why_instead_of_expired);
    RUN_TEST(test_a_last_answer_ends_the_window_as_it_says);
    RUN_TEST(test_the_dashboard_can_end_a_window);
    RUN_TEST(test_failed_questions_keep_the_window_and_rate_limits_slow_it);
    RUN_TEST(test_a_window_that_does_not_open);
    RUN_TEST(test_window_length_has_a_default_and_a_cap);
    RUN_TEST(test_window_survives_the_wrap_of_the_clock);
    RUN_TEST(test_answers_after_the_end_change_nothing);
    RUN_TEST(test_a_retry_starts_a_fresh_window);
    RUN_TEST(test_the_longest_code_fits);
    RUN_TEST(test_a_window_gets_a_task_and_the_task_ends_with_it);
    RUN_TEST(test_a_window_opened_during_a_hanging_request_is_taken_over);
    RUN_TEST(test_a_task_that_could_not_be_created_leaves_room_for_the_next);
    RUN_TEST(test_ble_fields);
    RUN_TEST(test_ble_fields_are_cut_safely);
    RUN_TEST(test_error_codes_for_the_screen_and_the_remote);
    RUN_TEST(test_countdown);
    RUN_TEST(test_play_is_reported_unless_the_dashboard_said_there_is_no_owner);
    RUN_TEST(test_a_code_that_is_out_may_bring_an_owner);
    RUN_TEST(test_a_code_that_is_out_is_remembered_over_a_restart);
    RUN_TEST(test_an_answer_of_this_start_beats_the_one_kept_from_the_last);
    RUN_TEST(test_an_owner_is_new_only_once);
    return UNITY_END();
}
