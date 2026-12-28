#pragma once

// What the Wi-Fi setup page ("OSSM Setup") offers to a browser and how long it
// stays open, kept free of Arduino so the native tests can check it
// (test/test_setup_portal).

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

// The setup network has no password, so it doesn't stay open for good. It
// closes this long after the last page a browser asked for, as on the RADR.
inline constexpr unsigned IDLE_LIMIT_S = 300;
// Typing a password asks for no page. While a phone or computer is on the
// setup network, the page waits longer; a phone that joins by itself and is
// forgotten there does not hold it open for ever.
inline constexpr unsigned OCCUPIED_LIMIT_S = 900;

// The limit that holds now, in seconds since the last page. 0 is no limit, and
// the count starts again after it: the OSSM is joining a network.
constexpr unsigned idleLimitSeconds(bool joining, int devicesOnNetwork) {
    if (joining) return 0;
    return devicesOnNetwork > 0 ? OCCUPIED_LIMIT_S : IDLE_LIMIT_S;
}

// Closes the setup page. Exit in the browser closes it as well, and
// WiFiManager must not be asked to close a page that is closed already.
template <typename Manager>
void close(Manager &manager) {
    if (manager.getConfigPortalActive()) manager.stopConfigPortal();
}

// What the open page's task does next.
enum class Next {
    Stay,    // the page is open
    Online,  // the OSSM is on Wi-Fi, set here, over Bluetooth or by itself
    Exit,    // Exit was chosen in the browser
    Closed,  // nobody used the page
};

// One look at the page. For every answer but Stay the setup network is off
// already, so it never outlives its page.
template <typename Manager>
Next look(Manager &manager, bool online, bool exitChosen) {
    if (online) {
        close(manager);
        return Next::Online;
    }
    if (manager.getConfigPortalActive()) return Next::Stay;
    return exitChosen ? Next::Exit : Next::Closed;
}

// What the page's task still tells the state machine. Closing the setup network
// takes about a second, and the page may have been left meanwhile. Another
// screen must not get the page's answer: `Done` starts the machine from the
// preflight screen.
constexpr Next answer(Next seen, bool pageOpen) {
    return pageOpen ? seen : Next::Stay;
}

}  // namespace setup_portal
