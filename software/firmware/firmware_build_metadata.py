Import("env")

import importlib.util
import os
from pathlib import Path

env.Append(
    CPPDEFINES=[
        (
            "FIRMWARE_BUILD_SHA",
            env.StringifyMacro(
                os.getenv("RELEASE_BUILD_SHA", os.getenv("GITHUB_SHA", "unknown"))
            ),
        )
    ]
)

# A crash or a restart stops the motor's step pulses first (src/services/crashStop.cpp).
env.Append(LINKFLAGS=["-Wl,--wrap=panicHandler", "-Wl,--wrap=xt_unhandled_exception", "-Wl,--wrap=esp_restart_noos"])

# A crash handler that hangs must not leave the OSSM dead: one upstream fix for the SDK.
spec = importlib.util.spec_from_file_location("patch_sdk", Path(env.subst("$PROJECT_DIR")).parent / "scripts/patch_sdk.py")
patch_sdk = importlib.util.module_from_spec(spec)
spec.loader.exec_module(patch_sdk)
patch_sdk.install(env)

# BENCH ONLY: what the crash handler sees, a crash handler that hangs, and pulses that go nowhere.
env.Append(LINKFLAGS=["-Wl,--wrap=panic_print_registers", "-Wl,--wrap=panic_print_backtrace"])
if os.getenv("CRASH_COUNT_PIN"):
    env.Append(CPPDEFINES=[("CRASH_COUNT_PIN", os.environ["CRASH_COUNT_PIN"]), "OSSM_HAT_INSPECT_BOOT"])

# Staging hardware observation uses the ordinary application and normal updates.
profile = env.subst("$PIOENV")
if profile == "staging" or profile.startswith("staging-") or profile == "hat-validation-16mb":
    env.Append(LINKFLAGS=["-Wl,--wrap=log_printf"])
    variant = "16mb" if profile == "hat-validation-16mb" else (profile.split("-", 1)[1] if "-" in profile else "16mb")
    env.Append(CPPDEFINES=[
        "RAD_HIL_ARDUINO_HTTP",
        ("RAD_HIL_PRODUCT", env.StringifyMacro("ossm")),
        ("RAD_HIL_VARIANT", env.StringifyMacro(variant)),
    ])
    if profile != "hat-validation-16mb" and os.getenv("RAD_HIL_HAT_LISTEN_ONLY") == "1":
        # Explicit shared-PC HIL builds retain a single master. Ordinary
        # staging users must still discover and poll a standalone HAT.
        env.Append(CPPDEFINES=["OSSM_HAT_LISTEN_ONLY"])

# Development screen rows and SDK logs share the serial writer.
if env.subst("$PIOENV").startswith("development") and "espidf" in env.get("PIOFRAMEWORK", []):
    env.Append(LINKFLAGS=["-Wl,--wrap=log_printf"])

# Model names describe this image's target, separate from measured physical RAM.
import sys
sys.path.insert(0, env.subst("$PROJECT_DIR"))
from serial_identity_build import install as install_serial_identity
install_serial_identity(env, "OSSM")
