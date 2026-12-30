#ifndef OSSM_SOFTWARE_EVENTS_H
#define OSSM_SOFTWARE_EVENTS_H

#include "boost/sml.hpp"
#include "homing_session.h"
namespace sml = boost::sml;

/**
 * These are the events that the OSSM state machine can respond to.
 * They are used in OSSM.h and can be called from anywhere in the code that has
 * access to an OSSM state machine
 *
 * For Example:
 *  ossm->sm.process_event(ButtonPress{});
 *
 *
 * There's nothing special about these events, they are just structs.
 * They just happen to be defined inside of the OSSM State Machine class.
 */
struct ButtonPress {};
struct LongPress {};

struct DoublePress {};

struct Done {};

// An old task cannot complete or fail a later homing request.
struct HomingPassDone { homing_session::Ticket ticket; uint8_t pass; };
struct HomingFailed { homing_session::Ticket ticket; const char *message; bool motorSilent = false; };

struct Error {};
struct EmergencyStop {};
// The pairing window with this number has ended, with an owner or without
// one. It never moves another page: a Done that came late would start a play
// mode whose preflight page had opened meanwhile.
struct PairingEnded { uint32_t window; bool paired; };
struct Home {};
struct MotorSafetyFault { uint64_t revision; };
struct MotorSafetyReviewed {};

// Posted by the play screen for the drive guard (services/driveGuard.h): the
// servo stopped on an alarm (errorState.message holds its text), or the
// motor is too hot to go on and the cool-down page takes over.
struct DriveAlarm {};
struct ThermalStop {};

// Posted by the constant-pressure hold's task once it has retracted after a
// long press or a menu request (src/ossm/pressure_hold): the mode can end.
// `unhome` for a long press, which leaves the machine unhomed as in every
// other mode.
struct PressureHoldLeft { uint64_t revision; bool unhome; };

// Posted by teach by hand's task once it has stopped recording and put the
// drive's own values back (src/ossm/teach): the mode can end. `unhome` for a
// long press, or when the carriage moved against home while the drive's
// output was off (the next play homes first).
struct TeachLeft { uint64_t revision; bool unhome; };

// Posted by Find Depth's task once it has retracted and dropped the cap
// (src/ossm/find_depth): the mode can end.
struct FindDepthLeft { uint64_t revision; };

struct BleClick {};
struct ReturnToMenu {};

// Posted by the OTA update task when no update was applied (no newer version,
// or the check/download failed) so the SM leaves "checking" and shows the
// no-update page.
struct UpdateUnavailable {};
// Posted by the OTA task once the resolver returned an artifact plan and the
// streamed install is starting (the OSSM reboots when it succeeds).
struct UpdateInstalling {};
// Posted by the OTA task when the resolver offered a newer version; the OSSM
// waits for a button press (or a second BLE go:update) before installing.
struct UpdateAvailable {};
// Posted by the OTA task on any failure; networkStatus.error holds the code.
struct UpdateFailed {};
// Posted by every update task as the last thing it does. Update may have been
// opened again after it gave its answer, and only one task runs at a time: a
// state machine that still waits for an answer starts the next check now.
struct UpdateTaskEnded {};

// Posted by the setup page's task when the page closed by itself because
// nobody used it.
struct WifiSetupClosed {};
// Posted by the setup page's task when a network was saved in the browser, and
// when the OSSM could not join it. The page then says so.
struct WifiJoinChanged {};

// Definitions to make the table easier to read.
static auto bleClick = sml::event<BleClick>;
static auto buttonPress = sml::event<ButtonPress>;
static auto longPress = sml::event<LongPress>;
static auto doublePress = sml::event<DoublePress>;
static auto done = sml::event<Done>;
static auto error = sml::event<Error>;
static auto home = sml::event<Home>;
static auto emergencyStopEvent = sml::event<EmergencyStop>;
static auto returnToMenu = sml::event<ReturnToMenu>;
static auto updateUnavailable = sml::event<UpdateUnavailable>;
static auto updateInstalling = sml::event<UpdateInstalling>;
static auto updateAvailable = sml::event<UpdateAvailable>;
static auto updateFailed = sml::event<UpdateFailed>;
static auto updateTaskEnded = sml::event<UpdateTaskEnded>;
static auto wifiSetupClosed = sml::event<WifiSetupClosed>;
static auto wifiJoinChanged = sml::event<WifiJoinChanged>;
#endif  // OSSM_SOFTWARE_EVENTS_H
