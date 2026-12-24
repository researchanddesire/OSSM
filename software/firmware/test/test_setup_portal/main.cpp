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

int main(int, char **) {
    UNITY_BEGIN();
    RUN_TEST(test_only_the_network_form_and_its_steps_are_served);
    RUN_TEST(test_the_menu_shows_nothing_that_is_refused);
    return UNITY_END();
}
