"""Pins the TLS, clock, platform and Wi-Fi memory options of every OSSM build configuration.

The full configurations (sdkconfig.production, .development, .staging) are used
as they are; the generated ones start from sdkconfig.defaults. Both kinds must
carry the same choices (rad-app#3160, rad-app#3161,
rad-app#3372, rad-app#3746).
"""

import unittest
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[2] / "software" / "firmware"

# Options that must never be enabled in any configuration file.
FORBIDDEN = (
    "CONFIG_ESP_TLS_INSECURE",
    "CONFIG_ESP_TLS_SKIP_SERVER_CERT_VERIFY",
    "CONFIG_MBEDTLS_SSL_PROTO_SSL3",
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1",
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1_1",
    "CONFIG_MBEDTLS_SSL_RENEGOTIATION",
)

# Options every base configuration must set.
REQUIRED = (
    "CONFIG_MBEDTLS_SSL_PROTO_TLS1_2",
    "CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE",
    "CONFIG_COMPILER_STACK_CHECK_MODE_NORM",
    "CONFIG_ESP32_DEFAULT_CPU_FREQ_240",
    "CONFIG_COMPILER_OPTIMIZATION_SIZE",
)

# Options with a number that every base configuration must set to exactly this.
# They are what the Wi-Fi driver may take of the internal RAM: src/services/wm.cpp
# starts it with these numbers and says why (a build with others stops there).
EXACT = {
    "CONFIG_ESP32_WIFI_STATIC_RX_BUFFER_NUM": "4",
    "CONFIG_ESP32_WIFI_DYNAMIC_RX_BUFFER_NUM": "6",
    "CONFIG_ESP32_WIFI_RX_BA_WIN": "6",
    "CONFIG_ESP32_WIFI_TX_BUFFER_TYPE": "1",
    "CONFIG_ESP32_WIFI_DYNAMIC_TX_BUFFER_NUM": "32",
}

BASE_CONFIGURATIONS = (
    "sdkconfig.defaults",
    "sdkconfig.development",
    "sdkconfig.production",
    "sdkconfig.staging",
)


def enabled_options(path):
    options = set()
    for line in path.read_text(errors="replace").splitlines():
        line = line.strip()
        if line.startswith("CONFIG_") and line.endswith("=y"):
            options.add(line[: -len("=y")])
    return options


def values(path, option):
    prefix = option + "="
    lines = (line.strip() for line in path.read_text(errors="replace").splitlines())
    return [line[len(prefix) :] for line in lines if line.startswith(prefix)]


class SdkconfigSecurityTests(unittest.TestCase):
    def test_configuration_files_exist(self):
        for name in BASE_CONFIGURATIONS:
            self.assertTrue((FIRMWARE / name).is_file(), name)

    def test_insecure_tls_options_are_off_everywhere(self):
        paths = sorted(FIRMWARE.glob("sdkconfig*"))
        self.assertTrue(paths)
        for path in paths:
            enabled = enabled_options(path)
            for option in FORBIDDEN:
                self.assertNotIn(option, enabled, f"{option} is enabled in {path.name}")

    def test_chosen_options_are_on_in_every_base_configuration(self):
        for name in BASE_CONFIGURATIONS:
            enabled = enabled_options(FIRMWARE / name)
            for option in REQUIRED:
                self.assertIn(option, enabled, f"{option} is not enabled in {name}")

    def test_wifi_memory_is_the_same_in_every_configuration(self):
        for path in sorted(FIRMWARE.glob("sdkconfig*")):
            for option, expected in EXACT.items():
                found = values(path, option)
                # The small files on top of sdkconfig.defaults need not name it.
                if path.name in BASE_CONFIGURATIONS or found:
                    self.assertEqual(found, [expected], f"{option} in {path.name}")


if __name__ == "__main__":
    unittest.main()
