#pragma once

// What the Wi-Fi setup page ("OSSM Setup") offers to a browser, kept free of
// Arduino so the native tests can check it (test/test_setup_portal).

#include <cstddef>
#include <cstring>

namespace setup_portal {

// The page offers only the network form and Exit.
inline constexpr const char *MENU[] = {"wifi", "exit"};
inline constexpr std::size_t MENU_SIZE = sizeof(MENU) / sizeof(MENU[0]);

// Setup needs the root page, the network form (`/wifi`, `/0wifi`), its save
// and exit. WiFiManager's other routes are answered with 404 before its own
// handlers. Firmware installs only through the verified update. The Lockbox
// and the RADR refuse the same routes.
inline constexpr const char *REFUSED_ROUTES[] = {
    "/erase", "/restart", "/info", "/param", "/paramsave",
    "/close", "/status",  "/update", "/u",
};
inline constexpr std::size_t REFUSED_ROUTE_COUNT =
    sizeof(REFUSED_ROUTES) / sizeof(REFUSED_ROUTES[0]);

inline bool routeRefused(const char *path) {
    if (path == nullptr) return true;
    for (const char *route : REFUSED_ROUTES) {
        if (std::strcmp(route, path) == 0) return true;
    }
    return false;
}

// Closes the setup page. Exit in the browser closes it as well, and
// WiFiManager must not be asked to close a page that is closed already.
template <typename Manager>
void close(Manager &manager) {
    if (manager.getConfigPortalActive()) manager.stopConfigPortal();
}

}  // namespace setup_portal
