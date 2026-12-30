#ifndef UI_TEXT_PAGES_H
#define UI_TEXT_PAGES_H

#include "DisplayTypes.h"
#include "Strings.h"

namespace ui {
    namespace pages {

        using namespace ui::strings;

        static const TextPage helpPage = {
            .title = helpTitle,
            .body = helpBody,
            .bottomText = helpBottom,
            .qrUrl = helpQr,
        };

        // Get Help after an error: its click restarts the OSSM and it homes
        // again, so it does not say "exit".
        static const TextPage errorHelpPage = {
            .title = helpTitle,
            .body = helpBody,
            .bottomText = errorHelpBottom,
            .qrUrl = helpQr,
        };

        // A title keeps the message under the header icons' row; a page
        // without one draws its body as a bold line across the top.
        static const TextPage updateCheckingPage = {
            .title = update,
            .body = updateChecking,
        };

        static const TextPage noUpdatePage = {
            .title = update,
            .body = noUpdateBody,
            .bottomText = noUpdateBottom,
        };

        static const TextPage updatingPage = {
            .title = updatingTitle,
            .body = updatingBody,
        };

        // In place of the play page or the pattern page while there is no
        // memory for it.
        static const TextPage pageWaitingPage = {
            .title = modeWaiting,
            .body = pageWaitingBody,
        };

        static const TextPage modeGaveUpPage = {
            .title = reasonLowMemory,
            .body = modeGaveUp,
        };

        // Subtitle is the mode that asked for the homing (menuStrings). The
        // menu draws this page with that mode highlighted, so the click is the
        // menu's own press.
        static const TextPage homedModePage = {
            .title = homedTitle,
            .bottomText = homedBottom,
        };

        static const TextPage errorPage = {
            .title = error,
            .bottomText = errorBottom,
        };

        // After leaving a tension test in which the belt slipped.
        static const TextPage beltSlippedPage = {
            .title = beltRehomeTitle,
            .body = beltSlippedBody,
            .bottomText = beltSlippedBottom,
        };

        // After a restart that nobody asked for.
        static const TextPage restartedPage = {
            .title = restartedTitle,
            .body = restartedBody,
            .bottomText = restartedBottom,
        };

        // Subtitle is filled at draw time with the reason (see Strings reason*),
        // and the body with what to do about it.
        static const TextPage updateFailedPage = {
            .title = updateFailedTitle,
            .bottomText = skip,
        };

        // The dashboard offered something that is not a signed R+D release for
        // this OSSM. Nothing was downloaded.
        static const TextPage updateRefusedPage = {
            .title = updateRefusedTitle,
            .subtitle = reasonUpdateRefused,
            .body = updateRefusedBody,
            .bottomText = skip,
        };

        // Body is filled at draw time with the two versions.
        static const TextPage updateUndonePage = {
            .title = updateUndoneTitle,
            .bottomText = skip,
        };

        // Subtitle is the offered version.
        static const TextPage updateAvailablePage = {
            .title = updateAvailableTitle,
            .bottomText = updateAvailableBottom,
        };

        // Subtitle and body are filled at draw time with the reason and what
        // to do about it (NetworkErrorText.h).
        static const TextPage pairingFailedPage = {
            .title = pairingFailedTitle,
            .bottomText = pairingRetry,
        };

        static const TextPage pairingExpiredPage = {
            .title = pairingExpiredTitle,
            .body = pairingExpiredBody,
            .bottomText = pairingRetry,
        };

        static const TextPage wifiDisconnectedPage = {
            .title = wifiSetup,
            .body = wifiBody,
            .bottomText = wifiBottom,
            .qrUrl = wifiQr,
        };

        static const TextPage pairingWifiPage = {
            .title = pairing,
            .body = wifiNeededBody,
            .bottomText = wifiBottom,
            .qrUrl = wifiQr,
        };

        static const TextPage updateWifiPage = {
            .title = update,
            .body = wifiNeededBody,
            .bottomText = wifiBottom,
            .qrUrl = wifiQr,
        };

        static const TextPage wifiClosedPage = {
            .title = wifiSetup,
            .subtitle = wifiClosed,
            .body = wifiClosedBody,
            .bottomText = wifiBottom,
        };

        static const TextPage wifiJoiningPage = {
            .title = wifiSetup,
            .subtitle = wifiJoining,
            .bottomText = wifiJoiningBottom,
        };

        static const TextPage wifiWrongPasswordPage = {
            .title = wifiSetup,
            .subtitle = wifiWrongPassword,
            .body = wifiWrongPasswordBody,
            .bottomText = wifiBottom,
        };

        static const TextPage wifiNotFoundPage = {
            .title = wifiSetup,
            .subtitle = wifiNotFound,
            .body = wifiNotFoundBody,
            .bottomText = wifiBottom,
        };

        static const TextPage wifiNotJoinedPage = {
            .title = wifiSetup,
            .subtitle = wifiNotJoined,
            .body = wifiNotJoinedBody,
            .bottomText = wifiBottom,
        };

        static const TextPage wifiConnectedPage = {
            .title = wifiSetup,
            .body = wifiConnected,
            .bottomText = wifiBottom,
        };

        // The code is the subtitle, and the footer counts down its time
        // (pairingTimeLeft). A click leaves the page.
        static const TextPage pairingPage = {
            .title = pairingTitle,
            .body = pairingBody,
            .bottomText = skip,
        };

        static const TextPage pairingConnectingPage = {
            .title = pairing,
            .body = pairingConnecting,
            .bottomText = skip,
        };

        static const TextPage pairingSuccessPage = {
            .title = pairedTitle,
            .body = pairedBody,
            .bottomText = skip,
        };

        // Body is filled at draw time with the ID (alreadyPairedBody).
        static const TextPage alreadyPairedPage = {
            .title = alreadyPairedTitle,
            .body = alreadyPairedNoId,
            .bottomText = skip,
        };

    }  // namespace pages
}  // namespace ui

#endif  // UI_TEXT_PAGES_H
