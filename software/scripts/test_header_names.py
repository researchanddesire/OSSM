#!/usr/bin/env python3
"""No header of ours may stand in the way of one of the C library's.

A disk that ignores upper and lower case (macOS, Windows) finds the screen's
Strings.h when a C file asks for <strings.h>, and the firmware then does not
build. GitHub's machines tell the two apart, so this gives the header the name
that such a disk finds it by.
"""
import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

HEADER = Path(__file__).resolve().parents[1] / "firmware/lib/ui/src/Strings.h"


class StringsHeader(unittest.TestCase):
    def test_a_c_file_still_gets_the_librarys_own(self):
        with tempfile.TemporaryDirectory() as folder:
            shutil.copy(HEADER, Path(folder, "strings.h"))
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
