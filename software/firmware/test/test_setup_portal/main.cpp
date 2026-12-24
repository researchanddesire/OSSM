// What the Wi-Fi setup page offers to a browser (src/services/setup_portal.h).
#include <unity.h>

#include <functional>
#include <string>
#include <vector>

#include "services/setup_portal.h"
#include "services/setup_reply.h"

using setup_portal::routeRefused;

void setUp() {}
void tearDown() {}

// Every route WiFiManager registers (setupHTTPServer), and whether setup
// needs it.
void test_only_the_network_form_and_its_steps_are_served() {
    for (const char *route : {"/", "/wifi", "/0wifi", "/wifisave", "/exit"}) {
        TEST_ASSERT_FALSE_MESSAGE(routeRefused(route), route);
    }
    for (const char *route : {"/update", "/u", "/erase", "/restart", "/info",
                              "/param", "/paramsave", "/close", "/status"}) {
        TEST_ASSERT_TRUE_MESSAGE(routeRefused(route), route);
    }
    TEST_ASSERT_TRUE(routeRefused(nullptr));
}

void test_the_menu_shows_nothing_that_is_refused() {
    for (const char *entry : setup_portal::MENU) {
        TEST_ASSERT_FALSE_MESSAGE(
            routeRefused((std::string("/") + entry).c_str()), entry);
    }
    TEST_ASSERT_EQUAL(2, setup_portal::MENU_SIZE);
}

namespace {

std::string replyPage(const setup_portal::Reply &reply) {
    std::string page;
    setup_portal::addReplyPage(page, reply);
    return page;
}

bool holds(const std::string &page, const char *text) {
    return page.find(text) != std::string::npos;
}

}  // namespace

// The phone's page asks again while the OSSM tries the network, and stops
// asking once there is an answer.
void test_the_answer_to_save_asks_again_until_the_login_is_over() {
    const std::string joining =
        replyPage({"Connecting", "This can take half a minute.", "Home"});
    TEST_ASSERT_TRUE(holds(
        joining, "<meta http-equiv=\"refresh\" content=\"3;url=/wifisave\">"));
    TEST_ASSERT_TRUE(holds(joining, "<h2>Connecting</h2>"));
    TEST_ASSERT_TRUE(holds(joining, "<b>Home</b>"));
    TEST_ASSERT_FALSE(routeRefused(setup_portal::SAVE_ROUTE));

    const std::string refused =
        replyPage({"Wrong Password", "Check the password and save it again."});
    TEST_ASSERT_FALSE(holds(refused, "refresh"));
    TEST_ASSERT_TRUE(holds(refused, "<h2>Wrong Password</h2>"));
    TEST_ASSERT_TRUE(holds(refused, "Check the password and save it again."));
    for (const std::string &page : {joining, refused}) {
        TEST_ASSERT_TRUE(holds(page, "<a href=\"/wifi\">"));
        TEST_ASSERT_EQUAL_STRING("</body></html>",
                                 page.substr(page.size() - 14).c_str());
        // answerSave() asks for this much memory at once.
        TEST_ASSERT_LESS_THAN(1200, page.size());
    }
}

// Whoever is in range can give a network any name.
void test_a_network_name_is_text_in_the_answer() {
    const std::string page = replyPage(
        {"Connecting", "", "<script>alert(\"1\")</script> & 'Co'"});
    TEST_ASSERT_FALSE(holds(page, "<script>"));
    TEST_ASSERT_TRUE(
        holds(page,
              "<b>&lt;script&gt;alert(&quot;1&quot;)&lt;/script&gt; &amp; "
              "&#39;Co&#39;</b>"));
    // The longest name, each letter written out.
    const std::string longest(32, '"');
    TEST_ASSERT_LESS_THAN(
        1200, replyPage({"Connecting", "This can take half a minute.",
                         longest.c_str()})
                  .size());
}

void test_the_page_closes_when_nobody_uses_it() {
    using setup_portal::idleLimitSeconds;
    TEST_ASSERT_EQUAL(300, idleLimitSeconds(false, 0));
    // Somebody may be typing a password.
    TEST_ASSERT_EQUAL(900, idleLimitSeconds(false, 1));
    TEST_ASSERT_EQUAL(900, idleLimitSeconds(false, 4));
    // No limit while the OSSM joins a network.
    TEST_ASSERT_EQUAL(0, idleLimitSeconds(true, 0));
    TEST_ASSERT_EQUAL(0, idleLimitSeconds(true, 1));
}

// WiFiManager deletes its web server when the page closes, and uses it once
// more when it is asked to close the page.
struct Manager {
    bool open = true;
    int closed = 0;

    bool getConfigPortalActive() const { return open; }
    void stopConfigPortal() {
        TEST_ASSERT_TRUE_MESSAGE(open, "closed twice");
        open = false;
        ++closed;
    }
};

void test_a_page_is_closed_once() {
    Manager left;
    setup_portal::close(left);
    TEST_ASSERT_EQUAL_INT(1, left.closed);
    // Its button is pressed once more, or the next attempt closes it first.
    setup_portal::close(left);
    TEST_ASSERT_EQUAL_INT(1, left.closed);

    Manager exitChosen;
    exitChosen.stopConfigPortal();
    setup_portal::close(exitChosen);
    TEST_ASSERT_EQUAL_INT(1, exitChosen.closed);
}

void test_the_network_never_outlives_its_page() {
    using setup_portal::look;
    using setup_portal::Next;
    Manager open;
    TEST_ASSERT_TRUE(look(open, false, false) == Next::Stay);
    TEST_ASSERT_TRUE(open.open);

    // The dashboard, the app or a remote set the network while the page is open.
    TEST_ASSERT_TRUE(look(open, true, false) == Next::Online);
    TEST_ASSERT_FALSE(open.open);
    TEST_ASSERT_EQUAL_INT(1, open.closed);

    // The form set it: WiFiManager closed the page itself.
    Manager form;
    form.open = false;
    TEST_ASSERT_TRUE(look(form, true, false) == Next::Online);
    TEST_ASSERT_EQUAL_INT(0, form.closed);

    TEST_ASSERT_TRUE(look(form, false, true) == Next::Exit);
    TEST_ASSERT_TRUE(look(form, false, false) == Next::Closed);
}

// `Done` starts the machine from Stroke Engine's preflight screen.
void test_a_page_that_was_left_tells_nothing() {
    using setup_portal::answer;
    using setup_portal::Next;
    for (Next seen : {Next::Online, Next::Exit, Next::Closed, Next::Stay}) {
        TEST_ASSERT_TRUE(answer(seen, true) == seen);
        TEST_ASSERT_TRUE(answer(seen, false) == Next::Stay);
    }
}

// The OSSM with its setup page, for setup_portal::serve(). WiFiManager takes
// about a second to close the setup network, and nothing may use it meanwhile.
class Ossm {
  public:
    using Next = setup_portal::Next;

    int tasks = 0;           // started for the setup network
    int networksOpened = 0;  // "OSSM Setup" switched on
    bool wifi = false;
    std::vector<Next> told;  // what the page on the screen was told

    // What happens in the seconds in which WiFiManager is busy.
    std::function<void()> whileOpening, whileLooking, whileClosing;
    // What one look at the page finds.
    std::function<Next()> looks = [] { return Next::Stay; };

    // The button, or a remote.
    void openPage() {
        TEST_ASSERT_FALSE(pageOpen_);
        pageOpen_ = true;
        if (turns_.opened(!wifi)) ++tasks;
    }
    void leavePage() { pageOpen_ = false; }
    void openAgain() {
        leavePage();
        openPage();
    }
    // A task runs from here to its end.
    void run() {
        setup_portal::serve(*this);
        TEST_ASSERT_TRUE_MESSAGE(network_ == Network::Off, "the network outlives its page");
    }

    bool pageOpen() const { return pageOpen_; }
    bool wanted() const { return pageOpen_ && turns_.asksForNetwork(); }
    std::uint32_t page() const { return turns_.page(); }
    bool done(std::uint32_t page) { return turns_.done(page); }
    bool online() const { return wifi; }
    void open() {
        TEST_ASSERT_TRUE_MESSAGE(network_ == Network::Off, "opened while it was open or closing");
        ++networksOpened;
        once(whileOpening);
        network_ = Network::On;
    }
    Next look() {
        TEST_ASSERT_TRUE_MESSAGE(network_ == Network::On, "used while it was closed or closing");
        TEST_ASSERT_LESS_THAN_INT_MESSAGE(100, ++looks_, "goes on for ever");
        once(whileLooking);
        const Next next = wifi ? Next::Online : looks();
        if (next != Next::Stay) close();
        return next;
    }
    void finish(Next next) {
        if (next == Next::Stay) {
            if (network_ == Network::On) close();
            return;
        }
        told.push_back(next);
        leavePage();
    }

  private:
    enum class Network { Off, On, Closing };

    void close() {
        network_ = Network::Closing;
        once(whileClosing);
        network_ = Network::Off;
    }
    static void once(std::function<void()> &happens) {
        const auto now = std::move(happens);
        happens = nullptr;
        if (now) now();
    }

    setup_portal::PageTurns turns_;
    bool pageOpen_ = false;
    Network network_ = Network::Off;
    int looks_ = 0;
};

void test_a_page_opened_while_the_network_closes_gets_a_new_one() {
    Ossm ossm;
    ossm.openPage();
    ossm.whileLooking = [&] { ossm.leavePage(); };
    ossm.whileClosing = [&] {
        ossm.openPage();
        // The new page is left as well, one look later.
        ossm.whileLooking = [&] { ossm.leavePage(); };
    };
    ossm.run();
    TEST_ASSERT_EQUAL_INT(1, ossm.tasks);
    TEST_ASSERT_EQUAL_INT(2, ossm.networksOpened);
    TEST_ASSERT_TRUE(ossm.told.empty());

    // The next page starts a task of its own.
    ossm.openPage();
    TEST_ASSERT_EQUAL_INT(2, ossm.tasks);
    ossm.whileLooking = [&] { ossm.leavePage(); };
    ossm.run();
    TEST_ASSERT_EQUAL_INT(3, ossm.networksOpened);
}

void test_leaving_and_opening_ten_times_uses_one_task() {
    Ossm ossm;
    ossm.openPage();
    std::function<void()> leave = [&] { ossm.leavePage(); };
    int again = 10;
    std::function<void()> open = [&] {
        if (again-- == 0) return;
        ossm.openPage();
        ossm.whileLooking = leave;
        ossm.whileClosing = open;
    };
    ossm.whileLooking = leave;
    ossm.whileClosing = open;
    ossm.run();
    TEST_ASSERT_EQUAL_INT(1, ossm.tasks);
    TEST_ASSERT_EQUAL_INT(11, ossm.networksOpened);
}

void test_a_page_left_again_before_the_network_is_closed_opens_nothing() {
    Ossm ossm;
    ossm.openPage();
    ossm.whileLooking = [&] { ossm.leavePage(); };
    ossm.whileClosing = [&] {
        ossm.openPage();
        ossm.leavePage();
    };
    ossm.run();
    TEST_ASSERT_EQUAL_INT(1, ossm.networksOpened);
    ossm.openPage();
    TEST_ASSERT_EQUAL_INT(2, ossm.tasks);
}

// The form's network is tried for up to some minutes, and nothing else waits.
void test_a_page_opened_while_a_network_is_tried_keeps_the_setup_network() {
    Ossm ossm;
    ossm.openPage();
    int look = 0;
    ossm.looks = [&] { return ++look < 3 ? setup_portal::Next::Stay : setup_portal::Next::Closed; };
    ossm.whileLooking = [&] { ossm.openAgain(); };
    ossm.run();
    TEST_ASSERT_EQUAL_INT(1, ossm.tasks);
    TEST_ASSERT_EQUAL_INT(1, ossm.networksOpened);
    // It is this page that hears of its end.
    TEST_ASSERT_EQUAL_size_t(1, ossm.told.size());
    TEST_ASSERT_TRUE(ossm.told[0] == setup_portal::Next::Closed);
}

void test_a_page_opened_while_the_network_starts_keeps_it() {
    Ossm ossm;
    ossm.openPage();
    ossm.whileOpening = [&] { ossm.openAgain(); };
    ossm.whileLooking = [&] { ossm.leavePage(); };
    ossm.run();
    TEST_ASSERT_EQUAL_INT(1, ossm.tasks);
    TEST_ASSERT_EQUAL_INT(1, ossm.networksOpened);
}

void test_the_end_of_one_page_is_not_told_to_the_next() {
    for (auto end : {setup_portal::Next::Exit, setup_portal::Next::Closed}) {
        Ossm ossm;
        ossm.openPage();
        ossm.looks = [&] { return end; };
        ossm.whileClosing = [&] {
            ossm.openAgain();
            ossm.looks = [] { return setup_portal::Next::Stay; };
            ossm.whileLooking = [&] { ossm.leavePage(); };
        };
        ossm.run();
        TEST_ASSERT_TRUE(ossm.told.empty());
        TEST_ASSERT_EQUAL_INT(2, ossm.networksOpened);
    }
}

void test_a_page_hears_that_the_ossm_is_on_wifi() {
    // Set in the form, over Bluetooth or by the station itself.
    Ossm ossm;
    ossm.openPage();
    ossm.whileLooking = [&] { ossm.wifi = true; };
    ossm.run();
    TEST_ASSERT_EQUAL_size_t(1, ossm.told.size());
    TEST_ASSERT_TRUE(ossm.told[0] == setup_portal::Next::Online);

    // Before the setup network was open.
    Ossm quick;
    quick.openPage();
    quick.wifi = true;
    quick.run();
    TEST_ASSERT_EQUAL_size_t(1, quick.told.size());
    TEST_ASSERT_EQUAL_INT(0, quick.networksOpened);

    // Left, and opened again before the station had connected.
    Ossm again;
    again.openPage();
    again.whileLooking = [&] {
        again.openAgain();
        again.wifi = true;
    };
    again.run();
    TEST_ASSERT_EQUAL_size_t(1, again.told.size());
    TEST_ASSERT_EQUAL_INT(1, again.networksOpened);
}

// The page then says that the OSSM is on Wi-Fi and stays until it is left.
void test_a_page_opened_on_wifi_is_left_alone() {
    Ossm ossm;
    ossm.wifi = true;
    ossm.openPage();
    TEST_ASSERT_EQUAL_INT(0, ossm.tasks);

    Ossm again;
    again.openPage();
    again.whileLooking = [&] { again.wifi = true; };
    again.whileClosing = [&] { again.openAgain(); };
    again.run();
    TEST_ASSERT_TRUE(again.told.empty());
    TEST_ASSERT_TRUE(again.pageOpen());
    TEST_ASSERT_EQUAL_INT(1, again.networksOpened);

    // The form's network was joined just before the page opened again.
    Ossm joined;
    joined.openPage();
    joined.whileLooking = [&] {
        joined.wifi = true;
        joined.openAgain();
    };
    joined.run();
    TEST_ASSERT_TRUE(joined.told.empty());
    TEST_ASSERT_TRUE(joined.pageOpen());
}

void test_the_next_page_tries_again_when_there_was_no_memory() {
    setup_portal::PageTurns turns;
    TEST_ASSERT_TRUE(turns.opened(true));
    TEST_ASSERT_FALSE(turns.opened(true));
    turns.notStarted();
    TEST_ASSERT_TRUE(turns.opened(true));
}

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_network_form_and_its_steps_are_served);
    RUN_TEST(test_the_menu_shows_nothing_that_is_refused);
    RUN_TEST(test_the_answer_to_save_asks_again_until_the_login_is_over);
    RUN_TEST(test_a_network_name_is_text_in_the_answer);
    RUN_TEST(test_the_page_closes_when_nobody_uses_it);
    RUN_TEST(test_a_page_is_closed_once);
    RUN_TEST(test_the_network_never_outlives_its_page);
    RUN_TEST(test_a_page_that_was_left_tells_nothing);
    RUN_TEST(test_a_page_opened_while_the_network_closes_gets_a_new_one);
    RUN_TEST(test_leaving_and_opening_ten_times_uses_one_task);
    RUN_TEST(test_a_page_left_again_before_the_network_is_closed_opens_nothing);
    RUN_TEST(test_a_page_opened_while_a_network_is_tried_keeps_the_setup_network);
    RUN_TEST(test_a_page_opened_while_the_network_starts_keeps_it);
    RUN_TEST(test_the_end_of_one_page_is_not_told_to_the_next);
    RUN_TEST(test_a_page_hears_that_the_ossm_is_on_wifi);
    RUN_TEST(test_a_page_opened_on_wifi_is_left_alone);
    RUN_TEST(test_the_next_page_tries_again_when_there_was_no_memory);
    return UNITY_END();
}
