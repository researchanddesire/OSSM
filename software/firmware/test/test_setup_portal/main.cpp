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

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_network_form_and_its_steps_are_served);
    RUN_TEST(test_the_menu_shows_nothing_that_is_refused);
    RUN_TEST(test_a_page_is_closed_once);
    return UNITY_END();
}
