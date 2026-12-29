#pragma once
// ESP-IDF's names for what the chip of the OSSM ALT reports (soc/reset_reasons.h).
enum soc_reset_reason_t {
    RESET_REASON_CHIP_POWER_ON = 0x01,
    RESET_REASON_SYS_SUPER_WDT = 0x12,
    RESET_REASON_CORE_USB_UART = 0x15,
    RESET_REASON_CORE_USB_JTAG = 0x16,
};
soc_reset_reason_t esp_rom_get_reset_reason(int core);
