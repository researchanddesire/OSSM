"""Host side of an emulator run: find the tools, start QEMU halted, let the
GDB driver (gdbside/driver.py) run the firmware, collect the run folder.
"""
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
QEMU_RELEASE = "esp_develop_9.2.2_20260417"
GDB_RELEASE = "17.1_20260402"
# 2^3 ns of firmware time per instruction (125 MIPS) on a clock that does not wait for the wall
# clock. A larger shift does not make runs faster: the time goes into debugger stops (README, "Speed").
ICOUNT = "shift=3,align=off,sleep=off"
# A running firmware reaches a hook many times a second. After this long without one it hangs.
STALL_S = 300


class EmulatorError(RuntimeError):
    pass


def home():
    """Where builds, tools and raw run folders live (never inside the repository)."""
    return os.environ.get("OSSM_EMU_HOME") or os.path.join(
        os.environ.get("XDG_CACHE_HOME") or os.path.expanduser("~/.cache"), "ossm-emulator")


def _which(env, name, extra):
    path = os.environ.get(env)
    if path:
        return path
    found = shutil.which(name)
    if found:
        return found
    for candidate in extra:
        if os.path.exists(candidate):
            return candidate
    return None


def find_tools():
    tools_dir = os.environ.get("OSSM_EMU_TOOLS") or os.path.join(home(), "tools")
    qemu = _which("QEMU_BIN", "qemu-system-xtensa", [
        os.path.join(tools_dir, "qemu/qemu/bin/qemu-system-xtensa"), "/opt/qemu/qemu/bin/qemu-system-xtensa"])
    gdb = _which("XTENSA_GDB", "xtensa-esp32-elf-gdb", [
        os.path.join(tools_dir, "xgdb/xtensa-esp-elf-gdb/bin/xtensa-esp32-elf-gdb"),
        "/opt/xgdb/xtensa-esp-elf-gdb/bin/xtensa-esp32-elf-gdb"])
    pio = _which("PIO", "pio", [os.path.expanduser("~/.platformio/penv/bin/pio"), "/tmp/pio-venv/bin/pio"])
    return {"qemu": qemu, "gdb": gdb, "pio": pio}


def _first_line(cmd):
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=60)
        return (out.stdout or out.stderr).splitlines()[0].strip()
    except (OSError, subprocess.SubprocessError, IndexError):
        return None


def tool_versions(tools):
    """{"qemu": "esp_develop_9.2.2_20260417", "gdb": "17.1"} as the tools report them."""
    qemu = _first_line([tools["qemu"], "--version"]) if tools.get("qemu") else None
    gdb = _first_line([tools["gdb"], "--version"]) if tools.get("gdb") else None
    m = re.search(r"\((esp_develop[^)]*)\)", qemu or "")
    g = re.search(r"(\d+\.\d+)(?:\.\d+)?_\d+", gdb or "") or re.search(r"(\d+\.\d+)", gdb or "")
    return {"qemu": m.group(1) if m else qemu, "gdb": g.group(1) if g else gdb}


def tooling_revision():
    """The commit of this tooling, with '+changes' when the folder is modified."""
    try:
        sha = subprocess.run(["git", "-C", HERE, "rev-parse", "HEAD"], capture_output=True, text=True,
                             check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", HERE, "status", "--porcelain", "--", "."], capture_output=True,
                               text=True, check=True).stdout.strip()
        return sha + ("+changes" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def load_stubs():
    with open(os.path.join(HERE, "stubs-ossm.json")) as f:
        return [[s["function"], s["returns"]] for s in json.load(f)]


def blank_efuse():
    """The 124-byte eFuse image `idf.py qemu` uses: nothing burned, chip revision 3."""
    blob = bytearray(124)
    blob[13] = 0x80
    blob[22] = 0x10
    return bytes(blob)


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def chip_lines(path):
    """What the chip and its bootloader said from just before the last start on.
    The firmware's own log stays out: this goes to a public build log."""
    with open(path, errors="replace") as f:
        lines = [line.rstrip() for line in f]
    starts = [i for i, line in enumerate(lines) if line.startswith("rst:0x")]
    lines = lines[max(starts[-1] - 25, 0):] if starts else lines
    return [line for line in lines if re.match(
        r"ets |rst:|configsip|clk_drv|mode:|load:|entry |Guru|Core|PC |A\d|EXC|LBEG|Backtrace|abort|Rebooting"
        r"|[IWE] \(\d+\) (boot|esp_image|cpu_start|app_init|heap_init|spi_flash|sleep|efuse|esp_core_dump)", line)][-90:]


def monitor(path, command):
    """The answer of QEMU's monitor to one command."""
    with socket.socket(socket.AF_UNIX) as s:
        s.settimeout(20)
        s.connect(path)
        with s.makefile("rw") as f:
            f.readline()                                    # the greeting

            def ask(execute, **arguments):
                f.write(json.dumps({"execute": execute, "arguments": arguments}) + "\n")
                f.flush()
                while True:
                    answer = json.loads(f.readline())       # events come in between
                    if "error" in answer:
                        raise EmulatorError(answer["error"].get("desc"))
                    if "return" in answer:
                        return answer["return"]
            ask("qmp_capabilities")
            return ask("human-monitor-command", **{"command-line": command})


class Session:
    """One boot of a flash image under QEMU, driven from GDB.

    The flash image is copied first (QEMU writes NVS into it); keep_flash
    names where the copy goes afterwards, which is how an image is primed.
    """

    def __init__(self, tools, flash, elf, out_dir, scenario=None, end_tick=0, wall_s=5400,
                 stacks=False, heap=False, icount=True, seed=1, gdb_port=None, live=None, keep_flash=None):
        if not tools.get("qemu") or not tools.get("gdb"):
            raise EmulatorError("QEMU or the Xtensa GDB was not found; run setup.sh (see README.md)")
        self.tools, self.flash, self.elf, self.out = tools, flash, elf, os.path.abspath(out_dir)
        self.keep_flash = keep_flash
        self.icount, self.seed = icount, seed
        self.wall_s = wall_s
        self.port = gdb_port or free_port()
        self.config = {
            "elf": os.path.abspath(elf), "out_dir": self.out, "gdb_port": self.port, "stubs": load_stubs(),
            "scenario": scenario, "end_tick": end_tick, "wall_s": wall_s,
            "recorder": {"stacks": bool(stacks or heap), "heap": bool(heap)}, "live": live,
        }
        self.work = None
        self.qemu = None
        self.gdb = None
        self.started = None

    def qemu_args(self):
        args = ["-M", "esp32", "-nographic",
                "-drive", f"file={self.work}/flash.bin,if=mtd,format=raw",
                "-drive", f"file={self.work}/efuse.bin,if=none,format=raw,id=efuse",
                "-global", "driver=nvram.esp32.efuse,property=drive,value=efuse",
                "-global", "driver=timer.esp32.timg,property=wdt_disable,value=true",
                "-nic", "user,model=open_eth", "-monitor", "none", "-serial", "chardev:serial",
                "-chardev", f"file,id=serial,path={self.out}/serial.log,append=on",
                "-qmp", f"unix:{self.work}/qmp.sock,server=on,wait=off",
                "-gdb", f"tcp:127.0.0.1:{self.port}", "-S"]
        if self.icount:
            args += ["-icount", ICOUNT]
        if self.seed is not None:
            args += ["-seed", str(self.seed)]
        return args

    def start(self):
        os.makedirs(self.out, exist_ok=True)
        for name in ("world.jsonl", "tasks.jsonl", "symbols.json", "result.json", "serial.log", "heartbeat", "stall.txt",
                     "qemu.log", "power-cut"):
            path = os.path.join(self.out, name)
            if os.path.exists(path):
                os.remove(path)
        self.work = tempfile.mkdtemp(prefix="ossm-emu-")
        shutil.copyfile(self.flash, os.path.join(self.work, "flash.bin"))
        with open(os.path.join(self.work, "efuse.bin"), "wb") as f:
            f.write(blank_efuse())
        with open(os.path.join(self.work, "config.json"), "w") as f:
            json.dump(dict(self.config, flash=os.path.join(self.work, "flash.bin")), f)
        self.power_on()
        env = dict(os.environ, OSSM_EMU_CONFIG=os.path.join(self.work, "config.json"))
        self.gdb = subprocess.Popen([self.tools["gdb"], "-q", "-batch", "-nx", "-x",
                                     os.path.join(HERE, "gdbside", "driver.py")], env=env,
                                    stdin=subprocess.DEVNULL,
                                    stdout=open(os.path.join(self.out, "gdb.log"), "w"),
                                    stderr=subprocess.STDOUT, start_new_session=True)
        self.started = time.time()
        return self

    def power_on(self):
        self.qemu = subprocess.Popen([self.tools["qemu"]] + self.qemu_args(), stdin=subprocess.DEVNULL,
                                     stdout=open(os.path.join(self.out, "qemu.log"), "a"),
                                     stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(1.0)
        if self.qemu.poll() is not None:
            raise EmulatorError(f"QEMU exited at once; see {self.out}/qemu.log")

    def cut_power(self, asked):
        """The scenario's power cut, or the restart after its crash: this QEMU
        ends, and a new one starts from the flash it left. The driver waits
        until the file is gone (world.power_cycle)."""
        self._kill(self.qemu)
        self.power_on()
        os.remove(asked)

    def wait(self, margin_s=300):
        """Wait for the driver to finish. The run ends itself at its firmware
        or wall limit; this only stops one in which the firmware hangs or never
        runs. A hang leaves stall.txt: where both processors stand."""
        deadline = self.started + self.wall_s + margin_s
        asked = None
        power_cut = os.path.join(self.out, "power-cut")
        try:
            while self.gdb.poll() is None:
                now = time.time()
                if os.path.exists(power_cut):
                    self.cut_power(power_cut)
                if now > deadline or self.qemu.poll() is not None:
                    break
                if asked is None and self.stalled(now):
                    asked = now
                    self.note_registers()
                    os.kill(self.gdb.pid, signal.SIGINT)    # the driver adds the backtraces and ends
                if asked is not None and now - asked > 180:
                    break
                time.sleep(0.5)
        finally:
            self.stop()
        return self.result()

    def stalled(self, now):
        """No hook for STALL_S. A live session may be paused, so it never counts."""
        try:
            return not self.config["live"] and now - os.path.getmtime(os.path.join(self.out, "heartbeat")) > STALL_S
        except OSError:
            return False

    def note_registers(self):
        """The chip's own lines since it last started, and QEMU's view of both
        processors, for when GDB does not answer."""
        with open(os.path.join(self.out, "stall.txt"), "a") as f:
            f.write("\n".join(chip_lines(os.path.join(self.out, "serial.log"))) + "\n")
            for _ in range(2):
                try:
                    f.write(monitor(os.path.join(self.work, "qmp.sock"), "info registers -a") + "\n")
                except (OSError, ValueError, EmulatorError) as e:
                    f.write(f"QEMU's registers could not be read: {e}\n")
                time.sleep(1)

    def stop(self):
        if self.qemu and self.qemu.poll() is None and self.gdb and self.gdb.poll() is None:
            # Stopping QEMU makes the driver's `continue` return, so it still writes its records.
            self._kill(self.qemu)
        if self.gdb:
            try:
                self.gdb.wait(timeout=60)
            except subprocess.TimeoutExpired:
                self._kill(self.gdb)
        if self.qemu:
            self._kill(self.qemu)
        if self.work:
            if self.keep_flash:
                shutil.copyfile(os.path.join(self.work, "flash.bin"), self.keep_flash)
            shutil.rmtree(self.work, ignore_errors=True)
            self.work = None

    @staticmethod
    def _kill(proc):
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=10)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except OSError:
                    pass
                proc.wait()

    def result(self):
        path = os.path.join(self.out, "result.json")
        if os.path.exists(path):
            with open(path) as f:
                return json.load(f)
        return {"outcome": "the emulator was stopped from outside", "finished": False, "panic": False,
                "restarts": 0, "wall_s": round(time.time() - (self.started or time.time()), 1)}
