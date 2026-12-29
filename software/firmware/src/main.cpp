#include "Arduino.h"
#include "OneButton.h"
#include "components/HeaderBar.h"
#include "esp_log.h"
#include "esp_system.h"
#include "ossm/Events.h"
#include "ossm/menu/menu.h"
#include "ossm/streaming/saved_pattern.h"
#include "ossm/OSSM.h"
#include "ossm/pages/pairing.h"
#include "ossm/state/state.h"
#include "press_pair.h"
#include "services/board.h"
#include "services/radHil.h"
#include "services/communication/mqtt.h"
#include "services/communication/nimble.h"
#include "services/communication/queue.h"
#include "services/display.h"
#include "services/encoder.h"
#include "services/heapDiag.h"
#include "services/led.h"
#include "services/newVersion.h"
#include "services/stepper.h"
#include "services/tasks.h"
#include "services/ossmHat.h"
#include "services/ossmHealth.h"
#include "services/priorityLoan.h"
#include "services/restAgain.h"
#include "services/restartRest.h"
#include "services/setup_join.h"
#include "services/wm.h"
#include "utils/alloc_watch.h"
#include "utils/firmware_md5.h"
#include "utils/update.h"

namespace sml = boost::sml;
using namespace sml;

/*
 *  ██████╗ ███████╗███████╗███╗   ███╗
 * ██╔═══██╗██╔════╝██╔════╝████╗ ████║
 * ██║   ██║███████╗███████╗██╔████╔██║
 * ██║   ██║╚════██║╚════██║██║╚██╔╝██║
 * ╚██████╔╝███████║███████║██║ ╚═╝ ██║
 *  ╚═════╝ ╚══════╝╚══════╝╚═╝     ╚═╝
 *
 * Welcome to the open source sex machine!
 * This is a product of Kinky Makers and is licensed under the MIT license.
 *
 * Research and Desire is a financial sponsor of this project.
 *
 * But our biggest sponsor is you! If you want to support this project, please
 * contribute, fork, branch and share!
 */

OneButton button(Pins::Remote::encoderSwitch, false);

// Only the button task uses these two.
static PressPair pressPair;
// The page on show has a double click, so a press waits for a second one.
static bool waitsForDoubleClick = false;

static bool pageHasDoubleClick() {
    return stateMachine->is("strokeEngine.idle"_s) ||
           stateMachine->is("strokeEngine.pattern"_s) ||
           stateMachine->is("streaming.idle"_s);
}

static void clickPage() {
    if (stateMachine->is("savedPatterns.idle"_s))
        stateMachine->process_event(menu::WiredPatternChoice{});
    else
        stateMachine->process_event(ButtonPress{});
}

#ifdef CONFIG_APP_ROLLBACK_ENABLE
// Keep Arduino core startup from accepting a pending image before OSSM has
// initialized enough of the application to confirm it explicitly.
extern "C" bool verifyRollbackLater() { return true; }
#endif

// The MQTT TLS session competes with homing for internal RAM and can leave
// the backward homing pass unable to start. The sign-in with the dashboard
// and MQTT start once the boot homing run is over (capped so comms still come
// up if something else stalls). Later re-homes pause and resume MQTT
// themselves.
// It used 2,112 of 4,608 B (Test Rig, 2026-12-12) and logs what was left.
static constexpr uint32_t bootWaitStackBytes = 3328;

// Stack of the task that starts Bluetooth and Wi-Fi. It was 24 KB, which only
// fits the largest heap region: the permanent Bluetooth and Wi-Fi blocks were
// placed above it, and when the task ended it left a 24 KB hole under them
// that later stacks and MQTT buffers cut up. 8 KB fits a smaller region, so
// those blocks start at the bottom of the large one. The task's deepest use
// was about 2 KB on the Test Rig (2026-12-11) and 3.4 KB in the emulator
// (first start of a new image, hashing included); it logs what was left.
static constexpr uint32_t commsStartStackBytes = 8192;

// Stack of the task that watches the button. Whatever a press does runs on
// it, up to the page or mode it opens. Playing a stored drawing with a double
// press goes deepest: 2.8 KB, too close to the 3 KB it had.
static constexpr uint32_t buttonTaskStackBytes = 4096;

static void waitForBootHoming() {
    for (int waited = 0; waited < 1200; waited++) {
        const bool bootHomingPending =
            stateMachine->is("idle"_s) || stateMachine->is("homing"_s) ||
            stateMachine->is("homing.forward"_s) ||
            stateMachine->is("homing.backward"_s);
        if (!bootHomingPending) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

// First start of a new image: hash it now that the boot homing run is over
// and before Bluetooth, Wi-Fi and MQTT start (getSketchMD5 needs a big
// buffer). Hashing stalls everything outside IRAM, which no longer holds up
// homing. Runs at low priority so the idle task still feeds the watchdog.
static void hashNewImageAfterBootHoming() {
    if (imageHashesReady()) return;
    waitForBootHoming();
    const UBaseType_t priority = uxTaskPriorityGet(nullptr);
    vTaskPrioritySet(nullptr, 1);
    cacheSketchMd5();
    vTaskPrioritySet(nullptr, priority);
    ossmHealthBoot();
}

static void signInAfterBootHoming() {
    waitForBootHoming();
    // Only schedules the sign-in with the dashboard: a timer starts it when
    // there is room, and tries again if there is none. MQTT's client is
    // created when it is over; internal RAM cannot hold both at once (see
    // lib/OSSMLogic/src/sign_in_schedule.h).
    pages::startSignIn();
}

void __attribute__((weak)) setup() {
    // Suppress verbose GPIO configuration logs
    esp_log_level_set("gpio", ESP_LOG_WARN);
    restAgain::begin();
    // Before anything a new version could fail in. May start the version
    // before this one instead.
    newVersion::begin();
#ifdef OSSM_HEAP_DIAG_ACTIVE
    heapDiagStart();  // before anything else allocates
#endif
    watchFailedAllocations();

    /** Board setup */
    initBoard(false);  // the drive-disable hold is finished below
    radHilStart();

    // Why the previous run ended (panic, task watchdog, brownout, ...), so an
    // unexpected restart leaves a cause in the USB log. See esp_reset_reason_t.
    ESP_LOGW("MAIN", "Starting OSSM; reset reason %d", static_cast<int>(esp_reset_reason()));

    // Display
    initDisplay();

    // Discovery must finish before homing selects its current sensor. The HAT
    // state machine has not started any motion during discovery.
    const uint32_t discoveryStarted = millis();
    while (!getOssmHatStatus().discoveryComplete &&
           millis() - discoveryStarted < 10000) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    // What is left of the 600 ms the drive is held disabled at start-up
    // (initStepper). The HAT search and the display start ran during it.
    finishStepperDisableHold();

    // Initialize header bar task
    initHeaderBar();

    // Create OSSM instance for backward compatibility (BLE command handling)
    ossm = new OSSM();
    // The BLE queues' locks are created on first use: take them here rather
    // than at a remote's first command, after the communication task's stack
    // has been freed around them.
    (void)messageQueue.empty();
    (void)targetQueue.empty();

    // The image's MD5 and SHA-256 come from NVS. On the first start of a new
    // image there are none yet: hashing stalls everything outside IRAM,
    // including the OSSM HAT readings homing stops on, so the communication
    // task hashes it after the boot homing run (hashNewImageAfterBootHoming)
    // and homing starts straight away (utils/firmware_md5.h).
    const bool imageHashesStored = loadStoredImageHashes();
    streaming::loadSavedPattern();

    // A crash, a dip in the supply or a power cut in a mode: the OSSM rests
    // until its own button is pressed. So it does after a crash of a version
    // that is new here, also when it was switched off since. No homing run is
    // about to start, so a new image is hashed here, before that press can
    // start one.
    const bool rests = restartRest::begin(imageHashesStored) || newVersion::rests();
    if (rests) restAgain::rest();
    if (rests && !imageHashesStored) cacheSketchMd5();

    // The production health boot record carries the image's SHA-256. It
    // registers its Wi-Fi hook before the communication task starts Wi-Fi;
    // on a new image's first start that task sends it after hashing.
    if (imageHashesReady()) ossmHealthBoot();

    // The board, the display, the HAT search and the stored settings are
    // through: a new version has come this far. It is confirmed now and not
    // later, because the state machine starts the boot homing run, and a flash
    // write holds up the core that sends its steps.
    newVersion::reached();
    ossmConfirmRunningImage();

    // Initialize state machine after global state is set up
    initStateMachine();

    // ialize LED for BLE and machine status indication
    ESP_LOGI("MAIN", "LED initialized for BLE and machine status indication");
    updateLEDForMachineStatus();  // Set initial LED state

    // // link functions to be called on events.
    button.attachPress([]() { pressPair.down(millis()); });
    button.attachClick([]() {
        if (pressPair.counts(millis(), waitsForDoubleClick)) clickPage();
    });
    button.attachDoubleClick([]() {
        // One that began as the second press of a quick pair is left out.
        if (!pressPair.counts(millis(), true)) return;
        // Two presses too quick to tell apart, on a page without one.
        if (!waitsForDoubleClick) return clickPage();
        // Only the physical switch may start a loop without a BLE lease.
        if (stateMachine->is("streaming.idle"_s)) {
            streaming::toggleWiredPattern();
        } else {
            stateMachine->process_event(DoublePress{});
        }
    });
    button.attachLongPressStart([]() {
        // Holding stops the machine, always. Only where it erases something
        // does it need a press of its own, not the second of a quick pair.
        if (pressPair.second() && (stateMachine->is("wifi.idle"_s) ||
                                   stateMachine->is("bleForget.idle"_s)))
            return;
        stateMachine->process_event(LongPress{});
    });

    xTaskCreatePinnedToCore(
        [](void *pvParameters) {
            while (true) {
                waitsForDoubleClick = pageHasDoubleClick();
                button.setClickMs(waitsForDoubleClick ? PressPair::pairMs : 0);
                button.tick();
                encoderClick.update(button.isIdle());
                restartRest::tick();
                newVersion::tick();
#if !OSSM_HAT_SERIAL_BACKEND
                // The OSSM ALT has no motor safety monitor to do it.
                priorityLoanLook();
#endif
                setup_join::storeAtRest();
                pages::storeAtRest();
                vTaskDelay(25 / portTICK_PERIOD_MS);
            }
        },
        "buttonTask", buttonTaskStackBytes, nullptr,
        configMAX_PRIORITIES - 1, &Tasks::buttonTaskH, 0);

    // Communication must remain available while homing and in motor-power
    // error states. This also makes diagnostics and recovery possible when the
    // drive supply is intentionally disconnected.
    xTaskCreatePinnedToCore(
        [](void *pvParameters) {
            ESP_LOGD("MAIN", "Initializing communication services");
            hashNewImageAfterBootHoming();
            pages::loadStoredPairing();
            initNimble();
            initWM();
            // The wait for the boot homing run goes to a small task, so this
            // one's stack is free while the machine homes. Held through the
            // wait (it was 24 KB then), it left 23 KB of internal RAM during
            // homing (17 KB with an OSSM HAT), and a remote connecting in
            // that window took it down to 1.0 to 5.8 KB (Test Rigs,
            // 2026-12-09): the window in which the second homing pass could
            // not create its task.
            if (xTaskCreatePinnedToCore(
                    [](void *) {
                        signInAfterBootHoming();
                        ESP_LOGW("MAIN", "Boot wait task: stack left=%u of %u",
                                 (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                                 (unsigned)bootWaitStackBytes);
                        vTaskDelete(nullptr);
                    },
                    "bootWait", bootWaitStackBytes, nullptr, 1, nullptr, 0) != pdPASS) {
                ESP_LOGW("MAIN", "Boot wait task did not start; waiting here");
                signInAfterBootHoming();
            }
            ESP_LOGW("MAIN", "Communication start task: stack left=%u of %u",
                     (unsigned)uxTaskGetStackHighWaterMark(nullptr),
                     (unsigned)commsStartStackBytes);
            vTaskDelete(nullptr);
        },
        "initNimbleTask", commsStartStackBytes, nullptr,
        configMAX_PRIORITIES - 1, nullptr, 0);
};

void __attribute__((weak)) loop() { vTaskDelete(nullptr); };
