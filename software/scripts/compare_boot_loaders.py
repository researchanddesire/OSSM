#!/usr/bin/env python3
"""compare_boot_loaders.py <firmware before> <firmware after> <environment>: what differs between the two boot loaders and their settings."""
import json
import subprocess
import sys
from pathlib import Path

MODES, SPEEDS = {0: "QIO", 1: "QOUT", 2: "DIO", 3: "DOUT"}, {0: 40, 1: 26, 2: 20, 15: 80}
sides = {name: Path(path) / ".pio/build" / sys.argv[3] for name, path in zip(("before", "after"), sys.argv[1:3])}


def settings(folder):
    return json.loads((folder / "config/sdkconfig.json").read_text())


def differences(one, two):
    return [f"  {key}: {one.get(key, '-')} -> {two.get(key, '-')}" for key in sorted(one.keys() | two.keys()) if one.get(key) != two.get(key)]


for name, folder in sides.items():
    data, app, own = (folder / "bootloader.bin").read_bytes(), settings(folder), settings(folder / "bootloader")
    nm = next(Path.home().glob(f".platformio/packages/toolchain-xtensa-{app['IDF_TARGET']}/bin/*-nm"))
    writes = " write_otadata" in subprocess.run([nm, folder / "bootloader.elf"], capture_output=True, text=True, check=True).stdout
    print(f"{name:7} {len(data):6} bytes, {MODES[data[2]]} {SPEEDS[data[3] & 15]} MHz {1 << (data[3] >> 4)} MB, log level {own['BOOTLOADER_LOG_LEVEL']}, "
          f"APP_ROLLBACK_ENABLE {own.get('BOOTLOADER_APP_ROLLBACK_ENABLE')} (in the firmware's settings {app.get('BOOTLOADER_APP_ROLLBACK_ENABLE')}), "
          f"its code is in: {writes}")
    unlike = differences(app, own)
    print(f"        {len(unlike)} settings differ between the firmware and its boot loader")
print("the firmware's settings, before -> after:", *(differences(*map(settings, sides.values())) or ["  the same"]), sep="\n")
print("the boot loader's settings, before -> after:", *(differences(*(settings(folder / "bootloader") for folder in sides.values())) or ["  the same"]), sep="\n")
