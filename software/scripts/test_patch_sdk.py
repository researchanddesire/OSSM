#!/usr/bin/env python3
import hashlib
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import patch_sdk

SDK = f"before\n    {patch_sdk.CRASH_WATCHDOG}\nafter\n"


class PatchTests(unittest.TestCase):
    def test_the_watchdog_resets_the_whole_chip(self):
        fixed = patch_sdk.free_hung_crash_handler(SDK)
        self.assertEqual(fixed, SDK.replace("RESET_SYSTEM", "RESET_RTC"))

    def test_a_missing_or_repeated_line_is_refused(self):
        for text in ("", SDK * 2):
            with self.subTest(length=len(text)), self.assertRaisesRegex(RuntimeError, "Expected one"):
                patch_sdk.free_hung_crash_handler(text)

    def test_another_version_of_the_sdk_is_refused(self):
        with self.assertRaisesRegex(RuntimeError, "differs from the reviewed"):
            patch_sdk.patch_source(SDK.encode())


class BuildTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name).resolve()
        self.project, self.framework = root / "project", root / "framework"
        self.source = self.framework / patch_sdk.SOURCE
        self.source.parent.mkdir(parents=True)
        self.source.write_text(SDK)
        reviewed = patch.object(patch_sdk, "SOURCE_SHA256", hashlib.sha256(SDK.encode()).hexdigest())
        reviewed.start()
        self.addCleanup(reviewed.stop)

    def test_the_copy_is_local_and_written_once(self):
        original, copy = patch_sdk.prepare_source(self.project, self.framework)
        self.assertEqual((original, copy.name), (self.source, self.source.name))
        self.assertTrue(copy.is_relative_to(self.project / ".pio"))
        self.assertIn("RESET_RTC", copy.read_text())
        self.assertEqual(self.source.read_text(), SDK)
        written = copy.stat().st_mtime_ns
        patch_sdk.prepare_source(self.project, self.framework)
        self.assertEqual(copy.stat().st_mtime_ns, written)

    def test_only_that_file_is_replaced(self):
        env = FakeEnvironment(self.project, self.framework)
        with patch("builtins.print"):
            patch_sdk.install(env)
            target, source = env.emit("panic.c.o", self.source)
            other = env.emit("other.c.o", self.source.with_name("other.c"))
        self.assertEqual(target, ["panic.c.o"])
        self.assertEqual(source, [str(self.project / ".pio/sdk-fixes/esp-idf-4.4.7/panic.c")])
        self.assertEqual([node.path for node in other[1]], [self.source.with_name("other.c")])


class FakeNode:
    def __init__(self, path):
        self.path = path

    def srcnode(self):
        return self

    def get_abspath(self):
        return str(self.path)


class FakeEnvironment:
    """As much of the PlatformIO build environment as install() uses."""

    def __init__(self, project, framework):
        self.project, self.framework = project, framework
        self.emitter = {".c": lambda target, source, env: (target, source)}

    def __getitem__(self, key):
        return {"BUILDERS": {"StaticObject": self}}[key]

    def subst(self, text):
        return text.replace("$PROJECT_DIR", str(self.project))

    def PioPlatform(self):
        return self

    def get_package_dir(self, name):
        return {"framework-espidf": str(self.framework)}[name]

    def File(self, path):
        return path

    def add_emitter(self, suffix, emitter):
        self.emitter[suffix] = emitter

    def emit(self, target, source):
        return self.emitter[".c"]([target], [FakeNode(source)], self)


if __name__ == "__main__":
    unittest.main()
