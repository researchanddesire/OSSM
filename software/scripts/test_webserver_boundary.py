"""Host tests for the form check of the Wi-Fi setup page."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
from unittest.mock import MagicMock

from webserver_boundary import (CHECK_DEFINITION, CHECK_FUNCTION, bound_multipart_boundary,
                                install, verify_link_map)


# Excerpt of arduino-esp32 2.0.17 libraries/WebServer/src/Parsing.cpp.
SOURCE = '''bool WebServer::_parseRequest(WiFiClient& client) {
      if (headerName.equalsIgnoreCase(FPSTR(Content_Type))){
        using namespace mime;
        if (headerValue.startsWith(FPSTR(mimeTable[txt].mimeType))){
          isForm = false;
        } else if (headerValue.startsWith(F("multipart/"))){
          boundaryStr = headerValue.substring(headerValue.indexOf('=') + 1);
          boundaryStr.replace("\\"","");
          isForm = true;
        }
      }
      _parseArguments(searchStr);
      if (!_parseForm(client, boundaryStr, _clientContentLength)) {
        return false;
      }
}

bool WebServer::_parseForm(WiFiClient& client, String boundary, uint32_t len){
            int fastBoundaryLen = 4 /* \\r\\n-- */ + boundary.length() + 1 /* \\0 */;
            char fastBoundary[ fastBoundaryLen ];
}
'''

PARSE_REQUEST = ".text._ZN9WebServer13_parseRequestER10WiFiClient"
CHECK = ".text." + CHECK_FUNCTION
ARCHIVE = ".pio/build/production-16mb/lib5f9/libWebServer.a(Parsing.cpp.o)"


def entries(*names, address="0x00000000400d5d8c"):
    return "".join(f" {name}\n                {address}      0x9b6 {ARCHIVE}\n"
                   for name in names)


def link_map(retained="", discarded=""):
    return ("Discarded input sections\n\n" + discarded +
            "\nMemory Configuration\n\nLinker script and memory map\n\n" + retained)


class PatchTests(unittest.TestCase):
    def test_adds_only_the_boundary_check_to_the_pinned_source(self):
        patched = bound_multipart_boundary(SOURCE)
        self.assertTrue(patched.startswith(CHECK_DEFINITION))
        check = patched.index(f"if (!{CHECK_FUNCTION}(boundaryStr.length())) {{")
        self.assertLess(check, patched.index("isForm = true;"))
        self.assertLess(check, patched.index("_parseForm(client, boundaryStr"))
        self.assertIn("return false;\n          }\n          isForm = true;", patched)
        check_block = patched[patched.rindex("\n", 0, check) + 1:
                              patched.index("          isForm = true;")]
        self.assertEqual(patched.replace(CHECK_DEFINITION, "", 1).replace(check_block, "", 1),
                         SOURCE)

    def test_refuses_changed_or_ambiguous_framework_source(self):
        changes = (
            ("boundaryStr.replace(", "boundaryStr.remove("),
            ("_parseRequest(WiFiClient& client)", "_parseRequest(NetworkClient &client)"),
            ("char fastBoundary[ fastBoundaryLen ];", "char fastBoundary[fastBoundaryLen];"),
            ("if (!_parseForm(", "if (!_parseMultipart("),
        )
        for old, new in changes:
            with self.subTest(changed=old):
                with self.assertRaises(ValueError):
                    bound_multipart_boundary(SOURCE.replace(old, new))
        with self.assertRaises(ValueError):
            bound_multipart_boundary(SOURCE + SOURCE)
        with self.assertRaises(ValueError):
            bound_multipart_boundary(bound_multipart_boundary(SOURCE))

    def test_boundary_length_rule(self):
        compiler = shutil.which("c++") or shutil.which("g++") or shutil.which("clang++")
        self.assertIsNotNone(compiler, "A C++ compiler is required")
        with tempfile.TemporaryDirectory(prefix="webserver-boundary-") as directory:
            source = Path(directory) / "rule.cpp"
            source.write_text("#include <cstddef>\n#include <cstdio>\n" + CHECK_DEFINITION + '''
int main() {
  const std::size_t lengths[] = {0, 1, 2, 69, 70, 71, 72, 200, 8192};
  for (std::size_t length : lengths) {
    std::printf("%zu:%d\\n", length, webserver_multipart_boundary_valid(length) ? 1 : 0);
  }
  return 0;
}
''')
            program = Path(directory) / "rule"
            subprocess.run([compiler, "-std=c++17", "-Wall", "-Werror", str(source),
                            "-o", str(program)], check=True)
            output = subprocess.run([str(program)], check=True, capture_output=True,
                                    text=True).stdout.split()
        self.assertEqual(output, ["0:0", "1:1", "2:1", "69:1", "70:1", "71:0", "72:0",
                                  "200:0", "8192:0"])


class InstallTests(unittest.TestCase):
    def test_build_compiles_the_checked_copy(self):
        with tempfile.TemporaryDirectory(prefix="webserver-install-") as directory:
            original = Path(directory) / "Parsing.cpp"
            original.write_text(SOURCE, encoding="utf-8")
            env = MagicMock()
            env.get.side_effect = lambda key, default=None: default
            env.subst.side_effect = lambda text: text.replace("$BUILD_DIR", directory)
            node = MagicMock()
            node.srcnode().get_abspath.return_value = str(original)

            install(env)
            configure_node, pattern = env.AddBuildMiddleware.call_args[0]
            configure_node(env, node)

            compiled = Path(env.Object.call_args[0][0])
            self.assertEqual(pattern, "*/WebServer/src/Parsing.cpp")
            self.assertNotEqual(compiled, original)
            self.assertEqual(compiled.read_text(encoding="utf-8"), bound_multipart_boundary(SOURCE))


class LinkMapTests(unittest.TestCase):
    def check(self, content, valid=False):
        with tempfile.TemporaryDirectory(prefix="webserver-map-") as directory:
            path = Path(directory) / "firmware.map"
            path.write_text(content)
            if valid:
                verify_link_map(path)
            else:
                with self.assertRaises(ValueError):
                    verify_link_map(path)

    def test_accepts_parser_linked_with_the_check(self):
        self.check(link_map(entries(PARSE_REQUEST, CHECK)), valid=True)
        single_line = f" {CHECK} 0x00000000400d6000 0x10 {ARCHIVE}\n"
        self.check(link_map(entries(PARSE_REQUEST) + single_line), valid=True)

    def test_accepts_firmware_without_the_web_server(self):
        self.check(link_map(entries(".text.setup")), valid=True)

    def test_refuses_parser_without_the_check(self):
        self.check(link_map(entries(PARSE_REQUEST)))
        self.check(link_map(entries(PARSE_REQUEST), discarded=entries(CHECK, address="0x0")))
        self.check(link_map(entries(PARSE_REQUEST) + entries(CHECK, address="0x0")))
        self.check(link_map(entries(".text._ZN9WebServer13_parseRequestER13NetworkClient")))

    def test_refuses_missing_or_malformed_map(self):
        self.check("")
        self.check(link_map() + link_map())
        with self.assertRaises(ValueError):
            verify_link_map(Path(tempfile.gettempdir()) / "webserver-missing.map")


if __name__ == "__main__":
    unittest.main()
