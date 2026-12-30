#include "update.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_flash.h>
#include <esp_log.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_system.h>

#include <atomic>
#include <memory>
#include <new>

#include "FirmwareUpdateRuntime.h"
#include "RefusedUpdate.h"
#include "constants/LogTags.h"
#include "constants/Version.h"
#include "ossm/Events.h"
#include "ossm/pages/update.h"
#include "ossm/state/network.h"
#include "ossm/state/state.h"
#include "services/bench_load.h"
#include "services/communication/mqtt.h"
#include "services/motorSafety.h"
#include "services/newVersion.h"
#include "utils/firmware_md5.h"
#include "utils/tls_session.hpp"

#ifndef FIRMWARE_BUILD_SHA
#define FIRMWARE_BUILD_SHA "unknown"
#endif

#ifndef FIRMWARE_TRACK
#define FIRMWARE_TRACK "main"
#endif

namespace {

std::uint32_t physicalFlashSizeBytes() {
    std::uint32_t size = 0;
    if (esp_flash_get_physical_size(nullptr, &size) == ESP_OK && size > 0) {
        return size;
    }
    return ESP.getFlashChipSize();
}

std::uint32_t otaSlotSizeBytes() {
    const esp_partition_t *partition =
        esp_ota_get_next_update_partition(nullptr);
    return partition == nullptr ? 0 : partition->size;
}

const char *currentPartitionLayout() {
    const esp_partition_t *app0 = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, nullptr);
    const esp_partition_t *app1 = esp_partition_find_first(
        ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, nullptr);
    if (app0 == nullptr || app1 == nullptr) return "unknown";
    if (app0->address == 0x10000 && app0->size == 0x780000 &&
        app1->address == 0x790000 && app1->size == 0x780000) {
        return "ossm-ota-16mb-v1";
    }
    if (app0->address == 0x10000 && app0->size == 0x1F0000 &&
        app1->address == 0x200000 && app1->size == 0x1F0000) {
        return "ossm-ota-v1";
    }
    return "unknown";
}

// The image's SHA-256 as stored for it (firmware_md5.h): the running image
// cannot change until a restart. Hashing it here took 1.5 to 1.65 s of core 0
// on every check, with IDLE0 kept out (Test Rig, 160 MHz, 2026-12-19).
std::string runningFirmwareHash() {
    return std::string(runningImageSha256Hex().c_str());
}

// A turn for IDLE0 between two steps that each hold core 0 for a second or
// more (researchanddesire/rad-app#3492). This task runs at priority 1, above
// IDLE0, so without a wait the answer's checks followed the key exchange in
// one stretch that, with a RADR's link up, outlasted the 5 s task watchdog.
void letIdleRun() { vTaskDelay(pdMS_TO_TICKS(10)); }

firmware::DeviceReport makeDeviceReport() {
    firmware::DeviceReport report;
    report.deviceType = "ossm";
    report.deviceId = std::string(WiFi.macAddress().c_str());
    report.reportedTrack = FIRMWARE_TRACK;
    report.currentVersion = VERSION;
    report.currentBuild = FIRMWARE_BUILD_SHA;
    report.firmwareHash = runningFirmwareHash();
    report.chip = std::string(ESP.getChipModel());
    report.chipRevision = ESP.getChipRevision();
    report.chipCores = ESP.getChipCores();
    report.hardwareRevision = "ossm-v1";
    report.flashSizeBytes = physicalFlashSizeBytes();
    report.psramSizeBytes = ESP.getPsramSize();
    report.otaSlotSizeBytes = otaSlotSizeBytes();
    report.partitionLayout = currentPartitionLayout();
    firmware::provenance::reconcile(report);
    return report;
}

void failUpdate(const char *code, const String &detail) {
    // A download that runs out of memory half way says so in its error.
    if (detail.startsWith("low-memory")) code = "low-memory";
    ESP_LOGE(UPDATE_TAG, "Firmware update failed (%s): %s", code, detail.c_str());
    networkStatus.error = code;
    stateMachine->process_event(UpdateFailed{});
}

// The complete HTTPS check and install runs isolated from the button task.
// TlsSession pauses MQTT for the duration (its TLS session would otherwise
// compete with the update client for heap) and refuses to start when the
// largest free block is below the measured TLS budget. Every exit is a state
// machine event so the display and the BLE state characteristic always show
// what happened; motor control is never invoked by this task.

// A release the OSSM may install: the dashboard's answer, and the image hash
// that the release's signature vouches for.
struct SignedOffer {
    firmware::Decision decision;
    std::string applicationSha256;
};

// The release on the update page. Only a check that accepted it puts it here,
// and the install takes it away. Both do so while they hold updateTaskRuns.
std::unique_ptr<SignedOffer> offer;

// One update task at a time. The page can be left while its check still runs,
// and opened again before the check has ended.
std::atomic<bool> updateTaskRuns{false};

// The board the dashboard picks releases for (hardwareVariantFor).
std::string boardVariant(const firmware::DeviceReport &report) {
#if defined(OSSM_ALT)
    return "alt";
#else
    return firmware::hardwareVariantFor(report.flashSizeBytes);
#endif
}

// An offer that is not a signed release of ours for this OSSM. Nothing was
// downloaded or written. The dashboard gets the reason with the next
// /firmware report, which follows when TlsSession lets MQTT connect again.
void refuseUpdate(const firmware::UpdateRefusal refusal,
                  const firmware::Decision &decision) {
    firmware::refusedUpdate().keep(refusal, decision);
    failUpdate("update-refused", firmware::describeUpdateRefusal(refusal));
}

// HTTPS check only. TlsSession pauses MQTT for the duration (its TLS session
// would otherwise compete with the update client for heap) and refuses to
// start when the largest free block is below the measured TLS budget. Every
// exit is a state machine event so the display and the BLE state
// characteristic always show what happened; motor control is never invoked.
void runCheck() {
    // First, before any return: it owns the MQTT pause ossmStartUpdate took.
    TlsSession tls("update-check");
    struct BenchHere {
        BenchHere() { benchCheckBegin(); }
        ~BenchHere() { benchCheckEnd(); }
    } benchHere;
    networkStatus.clearError();
    networkStatus.clearUpdate();
    offer.reset();
    ESP_LOGW(UPDATE_TAG, "Update check started: %s %s (%s)", VERSION,
             FIRMWARE_BUILD_SHA, FIRMWARE_TRACK);

    if (WiFi.status() != WL_CONNECTED) {
        failUpdate("wifi", "Wi-Fi is disconnected");
        return;
    }

    if (!tls.ok()) {
        failUpdate("low-memory", tls.error());
        return;
    }

    // Not on the stack: it takes about 1 KB. This check's own until it is
    // accepted, and gone with everything in it when it isn't.
    std::unique_ptr<SignedOffer> found(new (std::nothrow) SignedOffer());
    if (found == nullptr) {
        failUpdate("low-memory", "no memory for the answer");
        return;
    }
    firmware::Decision &decision = found->decision;
    String error;
    const firmware::DeviceReport report = makeDeviceReport();
    if (!firmware::postCheck(RAD_SERVER, report, decision, error)) {
        if (error == firmware::FOREIGN_ARTIFACT_ADDRESS) {
            refuseUpdate(firmware::UpdateRefusal::FOREIGN_ADDRESS, decision);
        } else {
            failUpdate(tls.failure("check-failed"), error);
        }
        return;
    }
    benchCheckHalf();
    letIdleRun();
    firmware::provenance::observeCurrent(report, decision);
    letIdleRun();
    // Before anything is downloaded: only a release signed by Research +
    // Desire for exactly this offer and this board goes on.
    firmware::UpdateRefusal refusal = firmware::provenance::stageUpdate(
        report, decision, boardVariant(report), found->applicationSha256);
    // Bench only: `real` loads a file that lies in this OSSM's own flash, and
    // nothing from the network.
    if (bench::fileAt != 0 && refusal == firmware::UpdateRefusal::MISSING_PROVENANCE) {
        refusal = firmware::UpdateRefusal::NONE;
        found->applicationSha256 = decision.artifacts[0].sha256;
    }

    ESP_LOGW(UPDATE_TAG,
             "Resolver assigned track=%s shouldUpdate=%s target=%s next=%s reason=%s",
             decision.assignedTrack.c_str(),
             decision.shouldUpdate ? "true" : "false",
             decision.targetVersion.c_str(), decision.nextHopVersion.c_str(),
             decision.reason.c_str());
    if (refusal != firmware::UpdateRefusal::NONE) {
        refuseUpdate(refusal, decision);
        return;
    }
    firmware::refusedUpdate().forget();
    // Both tokens are checked and stored by now. The install needs the
    // memory more (about 0.8 KB each).
    std::string().swap(decision.provenance);
    std::string().swap(decision.currentProvenance);
    if (!decision.shouldUpdate) {
        stateMachine->process_event(UpdateUnavailable{});
        return;
    }

    networkStatus.targetVersion = decision.nextHopVersion.empty()
                                      ? decision.targetVersion.c_str()
                                      : decision.nextHopVersion.c_str();
    offer = std::move(found);
    // The page was left: nobody can choose this release any more.
    if (!stateMachine->process_event(UpdateAvailable{})) offer.reset();
}

static_assert(
    OSSM_TLS_MIN_FREE_INSTALL == firmware::ArtifactConnection::FREE_TO_OPEN &&
        OSSM_TLS_MIN_LARGEST_INSTALL == firmware::ArtifactConnection::BLOCK_TO_OPEN,
    "the first connection of a download and the ones after a break need the same memory");

// Download + install of the offered decision, after confirmation. Same TLS
// rules as the check. Reboots on success.
void runInstall() {
    // First, before any return: it owns the MQTT pause ossmStartInstall took.
    if (bench::floorBytes == 0) bench::floorBytes = OSSM_TLS_MIN_FREE_INSTALL;
    TlsSession tls("update-install", true, bench::floorBytes,
                   OSSM_TLS_MIN_LARGEST_INSTALL);
    const BenchUntilHere benchUntilHere;
    networkStatus.clearError();
    // Taken away from the page: from here on nothing can exchange it.
    const std::unique_ptr<SignedOffer> chosen = std::move(offer);
    if (chosen == nullptr) {
        failUpdate("install-failed", "no update was offered");
        return;
    }
    if (WiFi.status() != WL_CONNECTED) {
        failUpdate("wifi", "Wi-Fi is disconnected");
        return;
    }

    if (!tls.ok()) {
        failUpdate("low-memory", tls.error());
        return;
    }

    // A version that could do all this works here, and it is the one to come
    // back to. Noted before the new one is switched on: with the power gone in
    // between, that one would not know where it came from.
    String error;
    if (!firmware::installSignedApplication(chosen->decision, chosen->applicationSha256,
                                            error, newVersion::settle)) {
        failUpdate(tls.failure("install-failed"), error);
        return;
    }

    benchPassed();
    benchRestarts();
}

void endUpdateTask() {
    updateTaskRuns = false;
    stateMachine->process_event(UpdateTaskEnded{});
    vTaskDelete(nullptr);
}

void updateTask(void *pvParameters) {
    runCheck();  // TlsSession restores MQTT when this returns
    endUpdateTask();
}

void installTask(void *pvParameters) {
    // The check that offered the release ends right after its answer.
    while (updateTaskRuns.exchange(true)) vTaskDelay(pdMS_TO_TICKS(10));
    if (offer != nullptr) benchBegin(offer->decision);
    runInstall();
    if (benchEnd()) {
        networkStatus.error = "bench-loaded";
        stateMachine->process_event(UpdateFailed{});
    }
    endUpdateTask();
}

}  // namespace


void ossmConfirmRunningImage() {
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running == nullptr ||
        esp_ota_get_state_partition(running, &state) != ESP_OK ||
        state != ESP_OTA_IMG_PENDING_VERIFY) {
        return;
    }

    const esp_err_t result = esp_ota_mark_app_valid_cancel_rollback();
    if (result == ESP_OK) {
        ESP_LOGW(UPDATE_TAG, "Confirmed pending OTA application");
    } else {
        ESP_LOGE(UPDATE_TAG, "Failed to confirm pending OTA application: %s",
                 esp_err_to_name(result));
    }
}

// With BLE connected and MQTT up the largest free block is ~9 KB (measured
// 2026-09-09), smaller than these tasks' stacks. Pausing MQTT first frees
// its TLS buffers; the TlsSession inside the task adopts the pause.
void ossmStartUpdate() {
    // The one that runs answers this page too, or starts the next check when
    // it ends (UpdateTaskEnded).
    if (updateTaskRuns.exchange(true)) return;
    pauseMqttForTls();
    if (xTaskCreatePinnedToCore(updateTask, "updateTask",
                                20 * configMINIMAL_STACK_SIZE, nullptr, 1,
                                nullptr, 0) != pdPASS) {
        resumeMqttAfterTls();
        updateTaskRuns = false;
        failUpdate("low-memory", "could not create update task");
    }
}

void ossmStartInstall() {
    if (bench::fileAt != 0) disarmMotorSafety();
    pauseMqttForTls();
    // A whole load used 6,328 bytes of it (Test Rig, 2026-12-24). What the
    // stack doesn't take is there for the connection.
    if (xTaskCreatePinnedToCore(installTask, "installTask",
                                12 * configMINIMAL_STACK_SIZE, nullptr, 1,
                                nullptr, 0) != pdPASS) {
        resumeMqttAfterTls();
        failUpdate("low-memory", "could not create install task");
    }
}
