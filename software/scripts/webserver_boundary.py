"""Check a form on the Wi-Fi setup page before it is read.

The setup page runs on the web server of the pinned Arduino core, 2.0.17. Every
build compiles a copy of libraries/WebServer/src/Parsing.cpp with the rule that
arduino-esp32 3.3.8 has for the boundary of a multipart form: 1 to 70
characters (RFC 2046). Background: researchanddesire/rad-app#3275.
"""
from pathlib import Path
import re

CHECK_FUNCTION = "webserver_multipart_boundary_valid"
PARSE_REQUEST_SYMBOL = "_ZN9WebServer13_parseRequestER10WiFiClient"

_PARSE_REQUEST = "bool WebServer::_parseRequest(WiFiClient& client) {"
_BOUNDARY = """          boundaryStr = headerValue.substring(headerValue.indexOf('=') + 1);
          boundaryStr.replace("\\"","");
          isForm = true;"""
# Reviewed with the change: where the boundary is used.
_UNCHANGED = (
    "if (!_parseForm(client, boundaryStr, _clientContentLength)) {",
    "char fastBoundary[ fastBoundaryLen ];",
)

CHECK_DEFINITION = """// The boundary of a multipart form has 1 to 70 characters (RFC 2046), the rule
// that arduino-esp32 3.3.8 has as well.
extern "C" __attribute__((noinline)) bool %s(size_t length)
{
  return length >= 1 && length <= 70;
}

""" % CHECK_FUNCTION

_CHECKED_BOUNDARY = _BOUNDARY.replace("          isForm = true;", """\
          if (!%s(boundaryStr.length())) {
            log_e("Multipart boundary length %%u is outside 1-70", boundaryStr.length());
            return false;
          }
          isForm = true;""" % CHECK_FUNCTION)


def bound_multipart_boundary(source):
    """Return the pinned Parsing.cpp with the boundary length check added."""
    for pinned in (_PARSE_REQUEST, _BOUNDARY) + _UNCHANGED:
        if source.count(pinned) != 1:
            raise ValueError("Pinned Arduino WebServer multipart parser changed; review required")
    source = source.replace(_PARSE_REQUEST, CHECK_DEFINITION + _PARSE_REQUEST)
    return source.replace(_BOUNDARY, _CHECKED_BOUNDARY)


_SECTION = re.compile(r"^[ \t]+(\.text\.\S+)(.*)$")
_ENTRY = re.compile(r"\s*(0x[0-9a-fA-F]+)\s+(0x[0-9a-fA-F]+)\s+\S.*")


def _retained_sections(content):
    marker = "Linker script and memory map"
    if content.count(marker) != 1:
        raise ValueError("Link map has no unique retained-section boundary")
    lines = content.split(marker, 1)[1].splitlines()
    retained = set()
    for index, line in enumerate(lines):
        section = _SECTION.match(line)
        if section is None:
            continue
        name, entry = section.groups()
        if not entry.strip() and index + 1 < len(lines):
            entry = lines[index + 1]
        fields = _ENTRY.fullmatch(entry)
        if fields and int(fields.group(1), 16) and int(fields.group(2), 16):
            retained.add(name)
    return retained


def verify_link_map(path):
    """Fail if the firmware links the WebServer parser without the check."""
    try:
        content = Path(path).read_text(encoding="utf-8")
    except (OSError, UnicodeError) as error:
        raise ValueError("WebServer link map is missing or unreadable") from error
    retained = _retained_sections(content)
    if (any(name.startswith(".text._ZN9WebServer13_parseRequest") for name in retained)
            and ".text." + CHECK_FUNCTION not in retained):
        raise ValueError("WebServer is linked without the multipart boundary check")


def _flat(values):
    if isinstance(values, str) or not hasattr(values, "__iter__"):
        yield str(values)
        return
    for value in values:
        yield from _flat(value)


def link_map_path(env):
    # The ESP-IDF build names the map after its CMake project. The linker
    # writes the last map option it receives.
    path = "$BUILD_DIR/${PROGNAME}.map"
    for flag in _flat(env.get("LINKFLAGS", [])):
        for prefix in ("-Wl,--Map=", "-Wl,-Map="):
            if flag.startswith(prefix):
                path = flag[len(prefix):].strip('"')
    return Path(env.subst(path))


def install(env):
    def configure_node(build_env, node):
        original = Path(node.srcnode().get_abspath())
        source = bound_multipart_boundary(original.read_text(encoding="utf-8"))
        destination = Path(build_env.subst("$BUILD_DIR")) / "configured-webserver" / "Parsing.cpp"
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not destination.exists() or destination.read_text(encoding="utf-8") != source:
            destination.write_text(source, encoding="utf-8", newline="\n")
        if "espidf" in env.get("PIOFRAMEWORK", []):
            # The ESP-IDF build of the Arduino component compiles its own
            # WebServer archive, searched after the project libraries. Request
            # the parser up front so the link takes this copy.
            env.AppendUnique(LINKFLAGS=["-Wl,-u," + PARSE_REQUEST_SYMBOL])
        return build_env.Object(str(destination),
                                CPPPATH=list(build_env.get("CPPPATH", [])) + [str(original.parent)])[0]

    def verify(source, target, env):
        verify_link_map(link_map_path(env))

    env.AddBuildMiddleware(configure_node, "*/WebServer/src/Parsing.cpp")
    env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", verify)
