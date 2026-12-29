"""Pins the TLS, clock, platform and Wi-Fi memory options of every OSSM build configuration.

The full configurations (sdkconfig.production, .development, .staging) are used
as they are; the generated ones start from sdkconfig.defaults. Both kinds must
carry the same choices (rad-app#3160, rad-app#3161,
rad-app#3372, rad-app#3746), and a changed default must reach a computer that
has built before.
"""

import ast
import configparser
import contextlib
import io
import os
import re
import tempfile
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


def drop_outdated_sdkconfig(project, workspace, options):
    """Runs that function of pre_build_script.py in a project of the test's own."""

    class Environment:
        @staticmethod
        def subst(name):
            return str({"$PROJECT_DIR": project, "$PROJECT_WORKSPACE_DIR": workspace}[name])

        @staticmethod
        def GetProjectOption(name, default):
            return options.get(name, default)

    tree = ast.parse((FIRMWARE / "pre_build_script.py").read_text())
    name = "drop_outdated_sdkconfig"
    tree.body = [node for node in tree.body if getattr(node, "name", None) == name]
    scope = {"env": Environment, "os": os, "re": re}
    exec(compile(tree, "pre_build_script.py", "exec"), scope)
    with contextlib.redirect_stdout(io.StringIO()) as said:
        scope[name]()
    return said.getvalue()


class OutdatedSdkconfigTests(unittest.TestCase):
    PATH = "board_build.esp-idf.sdkconfig_path"
    DEFAULTS = "board_build.cmake_extra_args"

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        # As on a Mac, where the temporary folder is reached through a link.
        self.real = Path(folder.name).resolve() / "real"
        self.real.mkdir()
        self.project = Path(folder.name) / "project"
        self.project.symlink_to(self.real, target_is_directory=True)
        self.workspace = self.project / ".pio"
        self.workspace.mkdir()

    def write(self, path, age):
        path.write_text("CONFIG_X=y\n")
        os.utime(path, (1_000_000 - age, 1_000_000 - age))
        return path

    def run_it(self, path, defaults='-DSDKCONFIG_DEFAULTS="sdkconfig.defaults;more.defaults"'):
        options = {self.PATH: str(path), self.DEFAULTS: defaults}
        return drop_outdated_sdkconfig(self.project, self.workspace, options)

    def environments(self):
        """The path of every environment in platformio.ini, as PlatformIO gives it."""
        ini = configparser.ConfigParser(interpolation=None, strict=False)
        ini.read(FIRMWARE / "platformio.ini")
        for section in ini.sections():
            if ini.has_option(section, self.PATH):
                option = ini.get(section, self.PATH)
                yield section, option.replace("${platformio.workspace_dir}", str(self.workspace))

    def test_a_changed_default_reaches_every_generated_file(self):
        found = list(self.environments())
        self.assertGreater(len(found), 5)
        for section, option in found:
            with self.subTest(section):
                path = self.project / option
                self.assertEqual(path.parent, self.workspace, "it is generated somewhere else")
                self.write(self.project / "sdkconfig.defaults", age=20)
                self.write(self.project / "more.defaults", age=20)
                self.write(path, age=10)
                self.assertEqual(self.run_it(option), "")
                self.assertTrue(path.is_file(), "nothing has changed")
                self.write(self.project / "more.defaults", age=0)
                self.assertIn("more.defaults has changed", self.run_it(option))
                self.assertFalse(path.exists(), "one of its defaults files is newer")
                self.assertEqual(self.run_it(option), "")

    def test_without_a_list_sdkconfig_defaults_counts(self):
        path = self.write(self.workspace / "sdkconfig.x", age=10)
        self.write(self.project / "sdkconfig.defaults", age=0)
        self.run_it(path, defaults="")
        self.assertFalse(path.exists())

    def test_a_workspace_folder_somewhere_else(self):
        self.workspace = self.real.parent / "elsewhere"
        self.workspace.mkdir()
        path = self.write(self.workspace / "sdkconfig.x", age=10)
        self.write(self.project / "sdkconfig.defaults", age=0)
        self.run_it(path)
        self.assertFalse(path.exists())

    def test_a_tracked_file_is_never_deleted(self):
        self.write(self.project / "sdkconfig.defaults", age=0)
        tracked = self.write(self.project / "sdkconfig.production", age=10)
        for option in ("sdkconfig.production", tracked, self.real / "sdkconfig.production",
                       ".pio/../sdkconfig.production", ""):
            with self.subTest(str(option)):
                self.assertEqual(self.run_it(option), "")
                self.assertTrue(tracked.is_file())


if __name__ == "__main__":
    unittest.main()
