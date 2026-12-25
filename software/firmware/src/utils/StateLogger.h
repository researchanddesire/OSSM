#ifndef OSSM_SOFTWARE_STATELOGGER_H
#define OSSM_SOFTWARE_STATELOGGER_H

#include <Arduino.h>

#include <cassert>
#include <cstring>

#include "boost/sml.hpp"
#include "constants/LogTags.h"
#include "services/radHil.h"

namespace sml = boost::sml;
using namespace sml;

/**
 * @brief Logs state machine events for the OSSM class.
 *
 * The StateLogger class is responsible for logging the events of the state
 * machine used in the OSSM class. The logging level can be adjusted according
 * to the project's needs. By default, only messages with a level of "LOG_DEBUG"
 * or above are shown. This can be modified in the platformio.ini file or by
 * adding one of the following build flags:
 */
struct StateLogger {
    // Its messages are for level 4. In the other images nobody can see them.
    static constexpr bool prints = CORE_DEBUG_LEVEL >= 4;

    template <class SM, class TEvent>
    void log_process_event(const TEvent&) {
        if constexpr (prints) printEvent(sml::aux::get_type_name<SM>(), sml::aux::get_type_name<TEvent>());
    }

    template <class SM, class TGuard, class TEvent>
    void log_guard(const TGuard&, const TEvent&, [[maybe_unused]] bool result) {
        if constexpr (prints)
            printGuard(sml::aux::get_type_name<SM>(), sml::aux::get_type_name<TGuard>(),
                       sml::aux::get_type_name<TEvent>(), result);
    }

    template <class SM, class TAction, class TEvent>
    void log_action(const TAction&, const TEvent&) {
        ESP_LOGV(STATE_MACHINE_TAG, "%s", sml::aux::get_type_name<SM>());
    }

    template <class SM, class TSrcState, class TDstState>
    void log_state_change(const TSrcState& src, const TDstState& dst) {
        radHilStateChanged(dst.c_str());
        if constexpr (prints) printStep(sml::aux::get_type_name<SM>(), src.c_str(), dst.c_str());
    }

private:
    // One copy of each for all states, events and guards. As part of the
    // functions above, each of them would have its own.
    [[gnu::noinline]] static void printEvent(const char* machine, const char* event) {
        ESP_LOGV(STATE_MACHINE_TAG, "%s", machine);
        // if the event name starts with "boost::ext::sml" then only TRACE it
        // to reduce verbosity
        if (strncmp(event, "boost::ext::sml", strlen("boost::ext::sml")) == 0) {
            ESP_LOGV(STATE_MACHINE_TAG, "%s", event);
        } else {
            ESP_LOGD(STATE_MACHINE_TAG, "%s", event);
        }
    }

    [[gnu::noinline]] static void printGuard(const char* machine, const char* guard, const char* event,
                                             bool result) {
        const char* answer = result ? "[PASS]" : "[DO NOT PASS]";
        ESP_LOGV(STATE_MACHINE_TAG, "%s: %s", answer, machine);
        ESP_LOGD(STATE_MACHINE_TAG, "%s: %s, %s", answer, guard, event);
    }

    [[gnu::noinline]] static void printStep(const char* machine, const char* from, const char* to) {
        ESP_LOGV(STATE_MACHINE_TAG, "%s", machine);
        ESP_LOGD(STATE_MACHINE_TAG, "%s -> %s", from, to);
    }
};
#endif  // OSSM_SOFTWARE_STATELOGGER_H
