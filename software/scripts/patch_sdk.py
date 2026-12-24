#!/usr/bin/env python3
"""Compile a reviewed upstream fix into the pinned ESP-IDF, from an ignored project-local copy of its source."""

from __future__ import annotations

import hashlib
import os
from pathlib import Path
import tempfile

SOURCE = Path("components/esp_system/panic.c")
SOURCE_SHA256 = "65d58fce51559a6f1ec72b904743420278a96956688948027d4a2a97b9707b7a"
UPSTREAM_FIX = "https://github.com/espressif/esp-idf/commit/68277df4695f7d4dbce939c5004bb175da180747"

# The watchdog behind the crash handler reset the digital part of the chip
# only. The other core stays stopped through such a reset, so a crash handler
# that hung could leave the OSSM dead until its power was cut. Upstream resets
# the RTC domain too, which lets the other core go.
CRASH_WATCHDOG = "wdt_hal_config_stage(&rtc_wdt_ctx, WDT_STAGE0, stage_timeout_ticks, WDT_STAGE_ACTION_RESET_SYSTEM);"


def patch_source(original: bytes) -> bytes:
    if hashlib.sha256(original).hexdigest() != SOURCE_SHA256:
        raise RuntimeError(f"ESP-IDF {SOURCE.name} differs from the reviewed 4.4.7; "
                           f"check whether it still needs {UPSTREAM_FIX}")
    return free_hung_crash_handler(original.decode("utf-8")).encode("utf-8")


def free_hung_crash_handler(text: str) -> str:
    if text.count(CRASH_WATCHDOG) != 1:
        raise RuntimeError(f"Expected one crash watchdog in {SOURCE.name}, found {text.count(CRASH_WATCHDOG)}")
    return text.replace(CRASH_WATCHDOG, CRASH_WATCHDOG.replace("RESET_SYSTEM", "RESET_RTC"))


def prepare_source(project: Path, framework: Path) -> tuple[Path, Path]:
    original = (framework / SOURCE).resolve()
    patched = patch_source(original.read_bytes())
    destination = project / ".pio/sdk-fixes/esp-idf-4.4.7" / SOURCE.name
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not destination.exists() or destination.read_bytes() != patched:
        descriptor, temporary = tempfile.mkstemp(prefix=f".{SOURCE.stem}-", dir=destination.parent)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(patched)
            os.replace(temporary, destination)
        finally:
            if os.path.exists(temporary):
                os.unlink(temporary)
    return original, destination.resolve()


def install(env) -> None:
    project = Path(env.subst("$PROJECT_DIR"))
    framework = Path(env.PioPlatform().get_package_dir("framework-espidf"))
    original, patched = prepare_source(project, framework)
    # The SDK's components bypass PlatformIO's build middleware. Its C object
    # emitter covers them too. The object keeps its name, by which the SDK's
    # linker rules find it.
    builder = env["BUILDERS"]["StaticObject"]
    previous = builder.emitter[".c"]

    def replace_source(target, source, env):
        target, source = previous(target, source, env)
        if len(source) == 1 and Path(source[0].srcnode().get_abspath()).resolve() == original:
            source = [env.File(str(patched))]
            print(f"SDK fix: compiling the checked copy of {patched.name}")
        return target, source

    builder.add_emitter(".c", replace_source)
