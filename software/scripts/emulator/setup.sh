#!/usr/bin/env bash
# setup.sh [prefix]: install Espressif's QEMU (ESP32) and the Xtensa GDB for emulator runs.
#
# Linux x86_64 only. The two archives are Espressif's own releases (the files ESP-IDF's
# tools/tools.json lists). Each is checked against its sha256 before it is unpacked; a
# mismatch stops the script. Nothing is installed system-wide except, when apt is there,
# the libraries QEMU and the GDB need and the machine lacks (libslirp0, libsdl2-2.0-0, libatomic1).
#
# Default prefix: $OSSM_EMU_TOOLS, else ${OSSM_EMU_HOME:-~/.cache/ossm-emulator}/tools, which is
# where ossm_emu.py looks. To move to a newer release, take the URL and sha256 from
# https://github.com/espressif/esp-idf/blob/master/tools/tools.json and change both here and
# QEMU_RELEASE / GDB_RELEASE in emulator.py.
set -euo pipefail

PREFIX=${1:-${OSSM_EMU_TOOLS:-${OSSM_EMU_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/ossm-emulator}/tools}}
QEMU=espressif/qemu/releases/download/esp-develop-9.2.2-20260417/qemu-xtensa-softmmu-esp_develop_9.2.2_20260417-x86_64-linux-gnu.tar.xz
QEMU_SHA=0eecb2a34a5586c0e59110f77b9343b7b336e82fdb0e1a30e1dc1bab8a547e35
GDB=espressif/binutils-gdb/releases/download/esp-gdb-v17.1_20260402/xtensa-esp-elf-gdb-17.1_20260402-x86_64-linux-gnu.tar.gz
GDB_SHA=73bc6c4e50b06dceb60e94b53aded61b7769be3cf563572269d9c8d643db8e95

if [[ "$(uname -s)-$(uname -m)" != "Linux-x86_64" ]]; then
  echo "setup.sh supports Linux x86_64 only (use the Dockerfile elsewhere)" >&2
  exit 1
fi

QEMU_BIN=$PREFIX/qemu/qemu/bin/qemu-system-xtensa
GDB_BIN=$PREFIX/xgdb/xtensa-esp-elf-gdb/bin/xtensa-esp32-elf-gdb

# GitHub's release URL first, then Espressif's mirror of the same files.
fetch() {
  local base
  for base in https://github.com https://dl.espressif.com/github_assets; do
    if curl --fail --silent --show-error --location --retry 3 "$base/$1" --output "$2"; then
      return 0
    fi
  done
  return 1
}

if [[ ! -x "$QEMU_BIN" || ! -x "$GDB_BIN" ]]; then
  D=$(mktemp -d)
  trap 'rm -rf "$D"' EXIT
  fetch "$QEMU" "$D/qemu.tar.xz"
  echo "$QEMU_SHA  $D/qemu.tar.xz" | sha256sum --check --quiet -
  fetch "$GDB" "$D/gdb.tar.gz"
  echo "$GDB_SHA  $D/gdb.tar.gz" | sha256sum --check --quiet -
  mkdir -p "$PREFIX/qemu" "$PREFIX/xgdb"
  tar -xJf "$D/qemu.tar.xz" -C "$PREFIX/qemu"
  tar -xzf "$D/gdb.tar.gz" -C "$PREFIX/xgdb"
fi

# Shared libraries: QEMU's user networking and display, and libatomic for the GDB builds with Python.
# Without libatomic the GDB wrapper silently falls back to its build without Python.
GDB_PYTHON=$(find "$PREFIX/xgdb/xtensa-esp-elf-gdb/bin" -name 'xtensa-esp-elf-gdb-3.*' | sort | head -n 1)
# (Each Python build of the GDB wants its own libpython; the final check below covers that.)
missing() { ldd "$QEMU_BIN" "$GDB_PYTHON" 2>/dev/null | grep "not found" | grep -v libpython || true; }
if [[ -n "$(missing)" ]]; then
  if command -v apt-get >/dev/null; then
    SUDO=""
    if [[ $EUID -ne 0 ]]; then SUDO=sudo; fi
    LIBRARIES="libslirp0 libsdl2-2.0-0 libatomic1"
    if [[ "${GITHUB_ACTIONS:-}" == true ]]; then
      # GitHub's machines ask the Ubuntu mirror of their own region first, and in one region it is
      # hundreds of times slower. So after 60 seconds the download goes to Ubuntu's own servers.
      download() { $SUDO timeout --kill-after=10 "$1" sh -c "apt-get update -qq && apt-get install -y -qq --no-install-recommends --download-only $LIBRARIES" >/dev/null; }
      if ! download 60; then
        echo "::warning::This machine's package mirror did not deliver within 60 seconds. Asking Ubuntu's own servers."
        $SUDO sed -i '/azure/d' /etc/apt/apt-mirrors.txt
        $SUDO rm -f /etc/apt/sources.list.d/microsoft-prod.*
        download 180
      fi
    else
      $SUDO apt-get update -qq
    fi
    $SUDO apt-get install -y -qq --no-install-recommends $LIBRARIES >/dev/null
  fi
  if [[ -n "$(missing)" ]]; then
    missing >&2
    echo "QEMU or the Xtensa GDB still misses the libraries above" >&2
    exit 1
  fi
fi

"$QEMU_BIN" --version | head -1
"$GDB_BIN" --version | head -1
# The GDB build must match a Python 3 on this machine; this fails clearly if it does not.
"$GDB_BIN" -q -batch -nx -ex "python import sys; print('GDB Python', sys.version.split()[0])"
echo "installed under $PREFIX"
