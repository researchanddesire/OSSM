#!/usr/bin/env python3
"""No header of ours may answer for another one on macOS or Windows.

Their disks ignore upper and lower case. When a C file asks for <strings.h>,
they find the screen's Strings.h first, and the firmware does not build.
GitHub's machines tell the two apart, so these checks look at the names. When
one fails, rename the header, or let it pass the other one on, as Strings.h
does. Run them after a build, which installs the packages they read.
"""
import os
import re
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[1] / "firmware"
PACKAGES = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"),
                "packages")
INCLUDE = re.compile(rb'^[ \t]*#[ \t]*include[ \t]*[<"]([^>"\n]+)[>"]', re.M)


def sources(folder):
    return (path for path in folder.rglob("*")
            if path.suffix in (".h", ".hpp", ".c", ".cpp") and path.is_file())


def our_headers():
    """Every header of ours by what an #include calls it, in lower case."""
    folders = [FIRMWARE / "src"] + [
        library / "src" if (library / "src").is_dir() else library
        for library in (FIRMWARE / "lib").iterdir()]
    return {path.relative_to(folder).as_posix().lower():
            (path.relative_to(folder).as_posix(), path)
            for folder in folders for path in sources(folder)
            if path.suffix in (".h", ".hpp")}


class HeaderNames(unittest.TestCase):
    def test_nobody_asks_for_one_of_ours_in_other_letters(self):
        packages = [*PACKAGES.glob("toolchain-xtensa-esp32"),
                    *PACKAGES.glob("framework-espidf*/components"),
                    *PACKAGES.glob("framework-arduinoespressif32/*/")]
        libraries = list(FIRMWARE.glob(".pio/libdeps/*"))
        if not (packages and libraries) and "CI" not in os.environ:
            self.skipTest("build the firmware first")
        self.assertTrue(packages and libraries)
        ours, taken = our_headers(), set()
        for folder in [*packages, *libraries, FIRMWARE / "src", FIRMWARE / "lib"]:
            for source in sources(folder):
                for name in set(INCLUDE.findall(source.read_bytes())):
                    name = name.decode("latin-1")
                    real, header = ours.get(name.lower(), (name, None))
                    if name != real and f"#include_next <{name}>" not in header.read_text():
                        taken.add(f"{header.name} answers for <{name}>, "
                                  f"which {source.name} asks for")
        self.assertEqual(sorted(taken), [])

    def test_a_c_file_gets_the_librarys_strings_h(self):
        with tempfile.TemporaryDirectory() as folder:
            shutil.copy(FIRMWARE / "lib/ui/src/Strings.h", Path(folder, "strings.h"))
            source = Path(folder, "main.c")
            source.write_text(
                "#include <strings.h>\n"
                'int main(void) { return strcasecmp("Stop", "stop"); }\n')
            built = subprocess.run(
                ["cc", "-Werror", "-fsyntax-only", "-I", folder, str(source)],
                capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)


if __name__ == "__main__":
    unittest.main()
