// What the Wi-Fi setup page offers to a browser (src/services/setup_portal.h).
#include <unity.h>

#include <string>

#include "services/setup_portal.h"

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

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_network_form_and_its_steps_are_served);
    RUN_TEST(test_the_menu_shows_nothing_that_is_refused);
    RUN_TEST(test_the_page_closes_when_nobody_uses_it);
    RUN_TEST(test_a_page_is_closed_once);
    RUN_TEST(test_the_network_never_outlives_its_page);
    RUN_TEST(test_a_page_that_was_left_tells_nothing);
    return UNITY_END();
}
