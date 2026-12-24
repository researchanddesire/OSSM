#pragma once

// What the Wi-Fi setup page ("OSSM Setup") offers to a browser and how long it
// stays open, kept free of Arduino so the native tests can check it
// (test/test_setup_portal).

#include <cstddef>
#include <cstdint>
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

// The OSSM answers Save itself, before WiFiManager's own handler, which would
// store the network untried and say nothing when it failed (WifiJoin.h).
inline constexpr const char *SAVE_ROUTE = "/wifisave";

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

// The setup network belongs to one task, from opening it to closing it.
// Closing takes about a second, trying a network can take minutes, and
// WiFiManager must not be used by two tasks: it has no lock, and reports the
// network as open until the end of that second. So a page that opens meanwhile
// is only noted here, and the running task goes on with it. The callers share
// a lock (pages/wifi.cpp).
class PageTurns {
  public:
    // A page opened. It asks for the setup network unless the OSSM is on
    // Wi-Fi. True: a task has to be started for it.
    bool opened(bool asksForNetwork) {
        ++page_;
        asksForNetwork_ = asksForNetwork;
        if (!asksForNetwork || running_) return false;
        running_ = true;
        return true;
    }

    // The page that opened last, and whether it asks for the network.
    std::uint32_t page() const { return page_; }
    bool asksForNetwork() const { return asksForNetwork_; }

    // The task has closed the network of this page. True: it ends. False:
    // another page has opened that asks for the network.
    bool done(std::uint32_t page) {
        if (page != page_ && asksForNetwork_) return false;
        running_ = false;
        return true;
    }

    // There was no memory for the task.
    void notStarted() { running_ = false; }

  private:
    std::uint32_t page_ = 0;
    bool asksForNetwork_ = false;
    bool running_ = false;
};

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
// takes about a second, and the page may have been left meanwhile, or left and
// opened again. Another screen must not get the page's answer: `Done` starts
// the machine from the preflight screen.
constexpr Next answer(Next seen, bool pageOpen) {
    return pageOpen ? seen : Next::Stay;
}

// What the setup network's task does, for one page after the other. `Setup` is
// what it works with (pages/wifi.cpp).
template <typename Setup>
void serve(Setup &setup) {
    std::uint32_t page = 0;
    do {
        page = setup.page();
        Next next = Next::Stay;
        if (setup.wanted()) {
            if (setup.online())
                next = Next::Online;
            else
                setup.open();
        }
        while (next == Next::Stay && setup.wanted()) {
            // A page that was left and opened again while a network was tried
            // finds the setup network still open.
            page = setup.page();
            next = setup.look();
        }
        setup.finish(answer(next, setup.wanted() && page == setup.page()));
    } while (!setup.done(page));
}

}  // namespace setup_portal
