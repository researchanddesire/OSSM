// On a disk that ignores upper and lower case (macOS, Windows) this file is also
// what the C library's <strings.h> leads to, from C files as well. So pass that
// on first, and keep the texts to C++.
#include_next <strings.h>

#if defined(__cplusplus) && !defined(UI_STRINGS_H)
#define UI_STRINGS_H

#include "Progmem.h"

namespace ui {
    namespace strings {

        // ============================================================
        // Branding
        // ============================================================
        static const char researchAndDesire[] PROGMEM =
            "Research & Desire         ";
        static const char kinkyMakers[] PROGMEM = "Kinky Makers       ";

        // ============================================================
        // General UI labels
        // ============================================================
        static const char error[] PROGMEM = "Error";
        // The error page's footer: a click opens Get Help.
        static const char errorBottom[] PROGMEM = "Click for help";
        static const char homing[] PROGMEM = "Homing";
        // After a mode chosen on the OSSM had to home first (#3456): homing
        // ends in the menu, and its click starts the mode.
        static const char homedTitle[] PROGMEM = "Homing done";
        static const char homedBottom[] PROGMEM = "Click to start";
        static const char idle[] PROGMEM = "Initializing";
        static const char savedPatterns[] PROGMEM = "Saved Patterns";
        static const char restart[] PROGMEM = "Restart";
        static const char settings[] PROGMEM = "Settings";
        static const char skip[] PROGMEM = "Click to exit";

        // ============================================================
        // Menu items / operation modes
        // ============================================================
        static const char simplePenetration[] PROGMEM =
            "Simple Penetration";
        static const char strokeEngine[] PROGMEM = "Stroke Engine";
        static const char warmUp[] PROGMEM = "Warm Up Mode";
        static const char rampTest[] PROGMEM = "Ramp Test";
        static const char beltTension[] PROGMEM = "Tension Check RS485";
        static const char tensionTestSimple[] PROGMEM = "Tension Check analog";
        static const char beltSlipTitle[] PROGMEM = "Belt Slipping";
        static const char beltSlipBody[] PROGMEM =
            "The belt skipped teeth while homing. Check its tension.";
        static const char beltSlipPress[] PROGMEM = "Click to test it";
        static const char beltRehomeTitle[] PROGMEM = "Belt Slipped";
        static const char beltRehomeBody[] PROGMEM = "Re-homing: the belt skipped during the tension test.";
        // Before that homing: the page waits for a click.
        static const char beltSlippedBody[] PROGMEM =
            "Take your hands away. The rod moves when you click.";
        static const char beltSlippedBottom[] PROGMEM = "Click to home";
        // After a crash or a power cut in a mode: the page waits for a click,
        // which homes. It doesn't say why it restarted: the OSSM can't know.
        static const char restartedTitle[] PROGMEM = "OSSM Restarted";
        static const char restartedBody[] PROGMEM =
            "Move clear of the rod. It goes all the way out when you click.";
        static const char restartedBottom[] PROGMEM = "Click to home";
        // While homing, with the voltage the board reads. The Error page has
        // its own text (motor_safety_text::noPower).
        static const char lowSupplyTitle[] PROGMEM = "Low Power";
        static const char lowSupplyBody[] PROGMEM =
            "The motor gets only %.1f V. Plug in the OSSM's power supply.";
        static const char lowSupplyDismiss[] PROGMEM = "Click to hide";
        // The Error page where the OSSM can go on without the servo's
        // readings (motor_safety_text::withOffer).
        static const char withoutHatBottom[] PROGMEM = "Click to go on";
        static const char powerGoodTitle[] PROGMEM = "Power Good";
        static const char powerGoodBody[] PROGMEM = "Homing continues.";
        static const char streaming[] PROGMEM = "Streaming (beta)";
        static const char deepThroatTrainerSync[] PROGMEM =
            "DeepThroat Sync";
        static const char pairing[] PROGMEM = "Pairing";
        static const char bluetoothPairing[] PROGMEM = "Bluetooth Pairing";
        static const char forgetBluetooth[] PROGMEM = "Forget Bluetooth";
        static const char driveLab[] PROGMEM = "Drive Tuning Lab";
        static const char stiffness[] PROGMEM = "Stiffness";
        static const char motorHealth[] PROGMEM = "Motor Health";
        // Play ended because the motor is too hot; back to the menu by itself.
        static const char coolDownTitle[] PROGMEM = "Motor too hot";
        static const char coolDownBody[] PROGMEM =
            "Wait until it is below %d C. Now %d C.";
        static const char pressureHold[] PROGMEM = "Pressure Hold";
        static const char teach[] PROGMEM = "Teach by Hand";
        static const char findDepth[] PROGMEM = "Find Depth";
        static const char update[] PROGMEM = "Update";
        static const char wifi[] PROGMEM = "Wi-Fi";

        // ============================================================
        // Play controls
        // ============================================================
        static const char speed[] PROGMEM = "Speed";
        static const char stroke[] PROGMEM = "Stroke";
        static const char sensation[] PROGMEM = "Sensation";
        static const char depth[] PROGMEM = "Depth";
        static const char buffer[] PROGMEM = "Buffer";
        static const char force[] PROGMEM = "Force";
        static const char accel[] PROGMEM = "Accel";
        static const char max[] PROGMEM = "Max";
        // While internal RAM has no room for the task that moves the motor, in
        // the play page's header. It is asked for during five seconds; after
        // that nothing moves until the mode is opened again (modeGaveUp), also
        // when there is room later and the page itself comes back.
        static const char modeWaiting[] PROGMEM = "Waiting for memory";
        // No room for the page itself, whose task also reads the speed knob.
        // The machine may be moving then.
        static const char pageWaitingBody[] PROGMEM =
            "The knob does nothing until the page is back. Hold the button to stop.";
        static const char modeGaveUp[] PROGMEM = "Open the mode again";
        // The page is back and the knob or an app asked for more in the
        // meantime: the speed waits until it is asked for anew.
        static const char speedKnobToZero[] PROGMEM = "Turn the knob to 0";
        static const char speedChange[] PROGMEM = "Change the speed";

        // ============================================================
        // Warnings / errors
        // ============================================================
        static const char speedWarning[] PROGMEM =
            "Decrease the speed to begin playing.";
        static const char homingTookTooLong[] PROGMEM =
            "Homing took too long. Please check your wiring and try again.";
        static const char strokeTooShort[] PROGMEM =
            "Stroke too short. Please check your drive belt.";
        static const char inDevelopment[] PROGMEM =
            "This feature is in development.";
        static const char noInternalLoop[] PROGMEM =
            "No display handler implemented.";
        static const char stateNotImplemented[] PROGMEM =
            "State: %u not implemented.";
        static const char youShouldNotBeHere[] PROGMEM =
            "You should not be here.";
        static const char measuringStroke[] PROGMEM = "Measuring Stroke";
        static const char noDescription[] PROGMEM =
            "No description available";

        // ============================================================
        // Help page
        // ============================================================
        static const char helpTitle[] PROGMEM = "Get Help";
        static const char helpBody[] PROGMEM = "On Discord,\nor GitHub";
        static const char helpBottom[] PROGMEM = "Click to exit";
        // Help opened from the error page: a click there restarts the OSSM,
        // which homes again. Short enough to clear the QR code (66 px).
        static const char errorHelpBottom[] PROGMEM = "Click to retry";
        static const char helpQr[] PROGMEM =
            "HTTPS://DOCS.RESEARCHANDDESIRE.COM/OSSM";

        // ============================================================
        // Update pages
        // ============================================================
        static const char updateChecking[] PROGMEM =
            "Checking for update...";
        static const char noUpdateBody[] PROGMEM = "No update available.";
        static const char noUpdateBottom[] PROGMEM = "Click to exit";
        static const char updatingTitle[] PROGMEM = "Updating OSSM...";
        static const char updatingBody[] PROGMEM =
            "Update is in progress. This may take a few minutes.";
        static const char updateFailedTitle[] PROGMEM = "Update Failed";
        // Under reasonLowMemory. The most memory is free after a restart.
        static const char updateLowMemoryBody[] PROGMEM =
            "Restart the OSSM\nand try again.";
        // An update without R+D's signature for exactly this OSSM.
        static const char updateRefusedTitle[] PROGMEM = "Update Refused";
        static const char updateRefusedBody[] PROGMEM =
            "Nothing was changed.\nTry again later or\nask R+D for help.";
        // A new version that kept crashing, or that the boot loader sent back.
        // With both versions; each has up to 11 characters.
        static const char updateUndoneTitle[] PROGMEM = "Update Undone";
        static const char updateUndoneBody[] PROGMEM = "%s had a problem.\n%s is back.";
        constexpr int updateUndoneSize = 56;
        static const char updateAvailableTitle[] PROGMEM = "Update Available";
        static const char updateAvailableBottom[] PROGMEM = "Click to install";
        static const char pairingFailedTitle[] PROGMEM = "Pairing Failed";
        // Reasons shown as the subtitle of the failed pages. Codes match
        // NetworkStatus::error (reported over BLE to the RADR).
        static const char reasonWifi[] PROGMEM = "Connect to Wi-Fi first";
        static const char reasonLowMemory[] PROGMEM = "Not enough memory";
        static const char reasonCheckFailed[] PROGMEM = "Could not reach server";
        static const char reasonInstallFailed[] PROGMEM = "Install failed";
        static const char reasonUpdateRefused[] PROGMEM =
            "Not a valid R+D update";
        static const char reasonPairingFailed[] PROGMEM = "Could not reach server";
        static const char reasonRateLimited[] PROGMEM = "Too many tries";
        static const char reasonReplaced[] PROGMEM = "A newer code exists";
        static const char reasonRefused[] PROGMEM = "Linked to an account";
        static const char reasonStorage[] PROGMEM = "Storage error";
        static const char reasonUnknown[] PROGMEM = "Unknown error";
        // What to do about it, under the reason, where that is not plain.
        static const char hintRateLimited[] PROGMEM =
            "Wait a few minutes,\nthen try again.";
        static const char hintRefused[] PROGMEM =
            "Unpair it on the\ndashboard, then retry.";
        static const char hintStorage[] PROGMEM =
            "Restart the OSSM,\nthen try again.";

        // ============================================================
        // WiFi pages
        // ============================================================
        static const char wifiSetup[] PROGMEM = "Wi-Fi Setup";
        static const char wifiBody[] PROGMEM =
            "Connect to\n'OSSM Setup'";
        static const char wifiBottom[] PROGMEM = "Click to exit";
        // Pairing and Update show the setup page when there is no Wi-Fi:
        // under their own title, with the reason first.
        static const char wifiNeededBody[] PROGMEM =
            "Needs Wi-Fi.\nConnect to\n'OSSM Setup'";
        static const char wifiQr[] PROGMEM =
            "WIFI:S:OSSM Setup;T:nopass;;";
        static const char ossmSetup[] PROGMEM = "OSSM Setup";
        // The setup network closed because nobody used it.
        static const char wifiClosed[] PROGMEM = "Setup has closed";
        static const char wifiClosedBody[] PROGMEM =
            "Nobody used it for\na few minutes.";
        // The network that was saved on the setup page. Its name is the body
        // while the OSSM tries it, and then this says why it is not on it.
        static const char wifiJoining[] PROGMEM = "Connecting...";
        static const char wifiJoiningBottom[] PROGMEM = "Click to cancel";
        static const char wifiWrongPassword[] PROGMEM = "Wrong password";
        static const char wifiWrongPasswordBody[] PROGMEM =
            "Check it on your phone\nand save it again.";
        static const char wifiNotFound[] PROGMEM = "Network not found";
        static const char wifiNotFoundBody[] PROGMEM =
            "The OSSM needs 2.4 GHz.\nPick a network again.";
        static const char wifiNotJoined[] PROGMEM = "Can't connect";
        static const char wifiNotJoinedBody[] PROGMEM =
            "Check the password, or\nmove closer to the router.";
        // The hold erases the saved network and restarts the OSSM.
        static const char wifiConnected[] PROGMEM =
            "Connected to Wi-Fi.\nHold the button to\nforget it and restart.";

        // ============================================================
        // Pairing page
        // ============================================================
        static const char pairingTitle[] PROGMEM = "Pair OSSM";
        static const char pairingBody[] PROGMEM =
            "Enter code\nor scan QR";
        static const char pairingConnecting[] PROGMEM = "Getting a code...";
        // The footer while a code shows: how long it still works, "4:59 left".
        static const char pairingTimeLeft[] PROGMEM = "%s left";
        static const char pairedTitle[] PROGMEM = "Paired!";
        static const char pairedBody[] PROGMEM =
            "Your OSSM is now\nlinked to your\naccount.";
        static const char alreadyPairedTitle[] PROGMEM = "Already Paired";
        // The last line is the ID that support finds this OSSM by.
        static const char alreadyPairedBody[] PROGMEM =
            "This OSSM is linked\nto an account.\nID %s";
        static const char alreadyPairedNoId[] PROGMEM =
            "This OSSM is linked\nto an account.";
        static const char pairingExpiredTitle[] PROGMEM = "Code Expired";
        static const char pairingExpiredBody[] PROGMEM =
            "Nobody used the\ncode in time.";
        static const char pairingRetry[] PROGMEM = "Click: retry  Hold: exit";

        // ============================================================
        // Bluetooth pairing pages
        // ============================================================
        static const char blePairWaiting[] PROGMEM =
            "Connect your phone,\ncomputer or remote.";
        static const char blePairWindow[] PROGMEM = "Open for 2 minutes";
        static const char blePairCode[] PROGMEM =
            "Type this code on the\ndevice that connects.";
        static const char blePairedTitle[] PROGMEM = "Paired!";
        static const char blePairedBody[] PROGMEM =
            "It can now use this\nOSSM over Bluetooth.";
        static const char blePairFailedTitle[] PROGMEM = "Pairing Failed";
        static const char blePairFailedBody[] PROGMEM =
            "Wrong code or\ncancelled. Connect\nagain to retry.";
        static const char blePairClosedBody[] PROGMEM =
            "Pairing closed.\nChoose Bluetooth\nPairing to try again.";
        static const char blePairUnavailable[] PROGMEM =
            "Could not start\npairing. Restart the\nOSSM and try again.";
        static const char bleForgetBody[] PROGMEM =
            "Hold the button to\nforget them all.";
        static const char bleForgetNone[] PROGMEM = "Nothing is paired.";
        static const char bleForgetting[] PROGMEM = "Forgetting...";
        static const char bleForgottenTitle[] PROGMEM = "Forgotten";
        static const char bleForgottenBody[] PROGMEM =
            "Also remove OSSM in\nyour phone's or\ncomputer's Bluetooth.";
        static const char bleForgetFailed[] PROGMEM =
            "Could not forget.\nPlease try again.";

        // ============================================================
        // Stroke Engine pattern names
        // ============================================================
        static const char patternName0[] PROGMEM = "Simple Stroke";
        static const char patternName1[] PROGMEM = "Teasing Pounding";
        static const char patternName2[] PROGMEM = "Robo Stroke";
        static const char patternName3[] PROGMEM = "Half'n'Half";
        static const char patternName4[] PROGMEM = "Deeper";
        static const char patternName5[] PROGMEM = "Stop'n'Go";
        static const char patternName6[] PROGMEM = "Insist";

        static const char* const strokeEngineNames[7] = {
patternName0, patternName1, patternName2,
patternName3, patternName4, patternName5,
patternName6,
        };

        // ============================================================
        // Stroke Engine pattern descriptions
        // ============================================================
        static const char patternDesc0[] PROGMEM =
            "Acceleration, coasting, deceleration equally split; no "
            "sensation.";
        static const char patternDesc1[] PROGMEM =
            "Speed shifts with sensation; balances faster strokes.";
        static const char patternDesc2[] PROGMEM =
            "Sensation varies acceleration; from robotic to gradual.";
        static const char patternDesc3[] PROGMEM =
            "Full and half depth strokes alternate; sensation affects speed.";
        static const char patternDesc4[] PROGMEM =
            "Stroke depth increases per cycle; sensation sets count.";
        static const char patternDesc5[] PROGMEM =
            "Pauses between strokes; sensation adjusts length.";
        static const char patternDesc6[] PROGMEM =
            "Modifies length, maintains speed; sensation influences "
            "direction.";

        static const char* const strokeEngineDescriptions[7] = {
patternDesc0, patternDesc1, patternDesc2,
patternDesc3, patternDesc4, patternDesc5,
patternDesc6,
        };

    }  // namespace strings
}  // namespace ui

#endif  // UI_STRINGS_H
