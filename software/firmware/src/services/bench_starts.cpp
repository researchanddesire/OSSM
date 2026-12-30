#include "bench_starts.h"

#include <Arduino.h>
#include <esp_ota_ops.h>
#include <esp_rom_sys.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <nvs.h>

#include <cstdlib>
#include <cstring>

#include "VersionTrial.h"
#include "ossm/OSSM.h"

namespace {
constexpr char kNote[] = "newVersion", kNoteKey[] = "trial";        // as services/newVersion.cpp has them
constexpr char kEarly[] = "benchStarts", kEarlyKey[] = "left", kEarlyBy[] = "by";

// Written in setup() and in the button task, read in the console task.
volatile uint32_t homes = 0, writes = 0, slowestUs = 0, lastUs = 0;

uint64_t idOf(const esp_app_desc_t &description) {
    uint64_t id;
    memcpy(&id, description.app_elf_sha256, sizeof id);
    return id;
}

uint64_t otherProgram() {
    esp_app_desc_t description;
    const esp_partition_t *other = esp_ota_get_next_update_partition(nullptr);
    return other != nullptr && esp_ota_get_partition_description(other, &description) == ESP_OK ? idOf(description) : 0;
}

bool readNote(VersionTrial::Note &note) {
    nvs_handle_t handle;
    if (nvs_open(kNote, NVS_READONLY, &handle) != ESP_OK) return false;
    size_t size = sizeof note;
    const bool has = nvs_get_blob(handle, kNoteKey, &note, &size) == ESP_OK && size == sizeof note;
    nvs_close(handle);
    return has;
}

uint8_t readEarly(uint64_t &by) {
    nvs_handle_t handle;
    uint8_t left = 0;
    by = 0;
    if (nvs_open(kEarly, NVS_READONLY, &handle) != ESP_OK) return 0;
    if (nvs_get_u8(handle, kEarlyKey, &left) != ESP_OK || nvs_get_u64(handle, kEarlyBy, &by) != ESP_OK) left = 0;
    nvs_close(handle);
    return left;
}

bool writeEarly(uint8_t left, uint64_t by) {
    nvs_handle_t handle;
    if (nvs_open(kEarly, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool done = nvs_set_u8(handle, kEarlyKey, left) == ESP_OK && nvs_set_u64(handle, kEarlyBy, by) == ESP_OK &&
                      nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return done;
}

bool wipe(const char *name) {
    nvs_handle_t handle;
    if (nvs_open(name, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool done = nvs_erase_all(handle) == ESP_OK && nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return done;
}

unsigned long half(uint64_t id) { return static_cast<unsigned long>(id & 0xffffffff); }
const char *word(bool value) { return value ? "true" : "false"; }

void tellNote() {
    VersionTrial::Note note;
    uint64_t by = 0;
    const bool has = readNote(note);
    const unsigned left = readEarly(by);
    char name[sizeof note.name + 1] = {};
    memcpy(name, note.name, sizeof note.name);
    String state;
    OSSM::writeStateName(state);
    Serial.printf("\nRAD_BENCH_NOTE {\"has\":%s,\"settled\":\"%08lx\",\"tried\":\"%08lx\",\"name\":\"%s\",\"step\":%u,\"failed\":%u,"
                  "\"crashed\":%u,\"shown\":%u,\"program\":\"%08lx\",\"other\":\"%08lx\",\"early\":%u,\"state\":\"%s\",\"homes\":%lu,"
                  "\"reset\":%d,\"writes\":%lu,\"slowest_us\":%lu,\"last_us\":%lu,\"up_ms\":%lu}\n",
                  word(has), half(note.settled), half(note.tried), name, note.step, note.failed, note.crashed, note.shown,
                  half(idOf(*esp_ota_get_app_description())), half(otherProgram()), left, state.c_str(),
                  static_cast<unsigned long>(homes), static_cast<int>(esp_reset_reason()), static_cast<unsigned long>(writes),
                  static_cast<unsigned long>(slowestUs), static_cast<unsigned long>(lastUs), static_cast<unsigned long>(millis()));
}

[[noreturn]] void crash(bool watchdog) {
    Serial.printf("\nRAD_BENCH_CRASH %s\n", watchdog ? "watchdog" : "abort");
    Serial.flush();
    delay(20);
    if (!watchdog) abort();
    portDISABLE_INTERRUPTS();
    for (;;) asm volatile("nop");
}
}  // namespace

void benchHomeAsked() { homes = homes + 1; }

void benchStored(uint32_t us) {
    writes = writes + 1;
    lastUs = us;
    if (us > slowestUs) slowestUs = us;
}

// Before the serial port is open: the restart follows at once.
bool benchSwitch(const esp_partition_t *other) {
    const int64_t began = esp_timer_get_time();
    const bool can = esp_ota_set_boot_partition(other) == ESP_OK;
    esp_rom_printf("\nRAD_BENCH_BACK {\"can\":%s,\"check_us\":%u,\"write_us\":%u}\n", word(can),
                   static_cast<unsigned>(esp_timer_get_time() - began), static_cast<unsigned>(lastUs));
    return can;
}

void benchEarly() {
    uint64_t by = 0;
    const uint8_t left = readEarly(by);
    if (left == 0 || by == idOf(*esp_ota_get_app_description()) || !writeEarly(left - 1, by)) return;
    esp_rom_printf("\nRAD_BENCH_CRASH early, %u left\n", left - 1u);
    abort();
}

bool benchStartsCommand(const char *command) {
    if (strcmp(command, "note") == 0) {
        tellNote();
    } else if (strcmp(command, "crash abort") == 0) {
        crash(false);
    } else if (strcmp(command, "crash watchdog") == 0) {
        crash(true);
    } else if (strncmp(command, "early ", 6) == 0) {
        const int want = atoi(command + 6);
        uint64_t by = 0;
        const bool done = want >= 0 && want <= 3 && writeEarly(want, idOf(*esp_ota_get_app_description()));
        Serial.printf("\nRAD_BENCH_EARLY {\"done\":%s,\"left\":%u}\n", word(done), readEarly(by));
    } else if (strcmp(command, "wipe") == 0) {
        const bool done = wipe(kNote) && wipe(kEarly);
        VersionTrial::Note note;
        uint64_t by = 0;
        const bool left = readNote(note) || readEarly(by) != 0;
        Serial.printf("\nRAD_BENCH_WIPED {\"done\":%s,\"left\":%s}\n", word(done), word(left));
    } else {
        return false;
    }
    return true;
}
