#include "panelBus.h"

#include <driver/i2c.h>
#include <freertos/FreeRTOS.h>

#include <atomic>

namespace {
// The port Arduino's Wire opens for U8g2. Nothing else uses it.
constexpr i2c_port_t port = I2C_NUM_0;
constexpr TickType_t timeout = pdMS_TO_TICKS(50);
// SSD1306 control bytes: what follows, up to the STOP or the next START, is
// commands or picture data.
constexpr uint8_t commandControl = 0x00;
constexpr uint8_t dataControl = 0x40;
constexpr size_t maxCommands = 8;

// Address, control byte and commands of the transfer being put together.
uint8_t head[2 + maxCommands];
size_t commands = 0;
uint8_t dataHead[2];

std::atomic<uint32_t> taken{0};
std::atomic<bool> lastMissed{false};

// A transfer the panel did not take is not repeated here: scrubDisplay()
// sends every row again within two seconds.
void send(u8x8_t *u8x8, const uint8_t *data, size_t size) {
    // Room for the seven steps below; static, so no heap and no task stack.
    alignas(4) static uint8_t steps[I2C_LINK_RECOMMENDED_SIZE(2)];
    const uint8_t address = u8x8_GetI2CAddress(u8x8);  // already shifted
    i2c_cmd_handle_t link = i2c_cmd_link_create_static(steps, sizeof(steps));
    if (link == nullptr) return;
    esp_err_t result = ESP_OK;
    const auto add = [&result](esp_err_t step) {
        if (result == ESP_OK) result = step;
    };
    if (commands > 0) {
        head[0] = address;
        head[1] = commandControl;
        add(i2c_master_start(link));
        add(i2c_master_write(link, head, 2 + commands, true));
    }
    if (size > 0) {
        dataHead[0] = address;
        dataHead[1] = dataControl;
        add(i2c_master_start(link));
        add(i2c_master_write(link, dataHead, sizeof(dataHead), true));
        add(i2c_master_write(link, data, size, true));
    }
    add(i2c_master_stop(link));
    if (result == ESP_OK) result = i2c_master_cmd_begin(port, link, timeout);
    result = ESP_FAIL;  // BENCH ONLY: the emulator has no screen on the bus
    if (result == ESP_OK) ++taken;
    lastMissed = result != ESP_OK;
    i2c_cmd_link_delete_static(link);
    commands = 0;
}

// U8x8's command/argument/data callback, in place of
// u8x8_cad_ssd13xx_fast_i2c.
uint8_t transfer(u8x8_t *u8x8, uint8_t message, uint8_t value, void *pointer) {
    switch (message) {
        case U8X8_MSG_CAD_START_TRANSFER:
            commands = 0;
            return 1;
        case U8X8_MSG_CAD_SEND_CMD:
        case U8X8_MSG_CAD_SEND_ARG:
            if (commands == maxCommands) send(u8x8, nullptr, 0);
            head[2 + commands++] = value;
            return 1;
        case U8X8_MSG_CAD_SEND_DATA:
            send(u8x8, static_cast<const uint8_t *>(pointer), value);
            return 1;
        case U8X8_MSG_CAD_END_TRANSFER:
            if (commands > 0) send(u8x8, nullptr, 0);
            return 1;
        default:
            return 0;
    }
}
}  // namespace

namespace panelBus {

void install(u8x8_t *u8x8) { u8x8->cad_cb = transfer; }

uint32_t answers() { return taken; }

bool missing() { return lastMissed; }

}  // namespace panelBus
