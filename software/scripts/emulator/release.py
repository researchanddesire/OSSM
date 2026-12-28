#!/usr/bin/env python3
"""release.py <old build> <new build> <flash size in MB> <out> [<boot loader>]: a new version's first starts, in the emulator.

Both builds are played as they are, without any help of the bench in them. The new one lies in the second program slot, marked as new, as
an update leaves it. Then: it starts and confirms itself; it starts again; the power goes before it confirms itself; the power goes while
it writes that down (the record is erased, not yet written). With a <boot loader> that one starts everything, not the old build's own.
"""
import hashlib
import json
import re
import struct
import sys
import threading
import traceback
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build as builder  # noqa: E402
import emulator  # noqa: E402

FIRST, SECOND = 0x10000, {4: 0x1F0000, 16: 0x790000}
RECORDS = (0xE000, 0xF000)
LOADER = slice(0x1000, 0x8000)
UNSET, NEW, TRIED, GOOD, GIVEN_UP = 0xFFFFFFFF, 0, 1, 2, 4
CONFIRMS = {"symbol": "ossmConfirmRunningImage", "label": "confirms"}
lock = threading.Lock()


def say(*words):
    with lock:
        print(*words, flush=True)


def record(number, mark):
    """One entry of the start record, as ESP-IDF writes it."""
    return (struct.pack("<I", number) + b"\xff" * 20 + struct.pack("<II", mark, check(number))).ljust(0x1000, b"\xff")


def check(number):
    return zlib.crc32(struct.pack("<I", number), 0xFFFFFFFF)


def marks(data):
    """[mark of the first slot, mark of the second]; None: no entry, or one that has never been used."""
    found = [None, None]
    for at in RECORDS:
        number, mark, crc = struct.unpack_from("<I20xII", data, at)
        if number not in (0, 0xFFFFFFFF) and crc == check(number):
            found[(number - 1) % 2] = mark
    return found


def program(data):
    """The program in the first slot of a flash image: as long as its header says."""
    data, at = data[FIRST:], 24
    for _ in range(data[1]):
        at += 8 + struct.unpack_from("<I", data, at + 4)[0]
    end = ((at + 16) & ~15) + 32
    assert hashlib.sha256(data[:end - 32]).digest() == data[end - 32:end], "not a sealed image"
    return data[:end]


class Release:
    def __init__(self, old, new, size, out, loader=None):
        self.old, self.new, self.out = builder.load(old), builder.load(new), Path(out)
        self.size, self.second, self.problems = int(size) << 20, SECOND[int(size)], []
        flash = bytearray(Path(self.old["flash"]).read_bytes()[:self.size])
        own = bytes(flash[LOADER]).rstrip(b"\xff")
        if loader:
            data = Path(loader).read_bytes()
            assert data[0] == 0xE9 and len(data) <= LOADER.stop - LOADER.start, "not a boot loader"
            flash[LOADER] = data.ljust(LOADER.stop - LOADER.start, b"\xff")
        else:
            data = own
        say(f"boot loader ({'given' if loader else 'the old build`s own'}): {len(data)} bytes, SHA-256 {hashlib.sha256(data).hexdigest()}")
        self.flash, self.image = flash, program(Path(self.new["flash"]).read_bytes())
        assert self.second + len(self.image) <= (self.size if self.size > 4 << 20 else 0x3D0000), "does not fit the slot"
        say(f"old {self.old['sha'][:8]} {self.old['env']}, {len(program(bytes(flash)))} bytes; new {self.new['sha'][:8]} {self.new['env']}, {len(self.image)} bytes; "
            f"{size} MB, second slot at {self.second:#x}")

    def expect(self, name, what, right):
        say(f"   {'OK ' if right else 'NOT'} {name}: {what}")
        if not right:
            self.problems.append(f"{name}: {what}")

    def put(self, name, data):
        path = self.out / f"{name}.in"
        path.write_bytes(data)
        return path

    def run(self, name, info, data, ends=None):
        """Starts `data` with the symbols of `info`. Returns (outcome, serial text, the flash afterwards)."""
        out, kept = self.out / name, self.out / f"{name}.flash"
        steps = [] if ends else [{"after": "menu", "do": [{"at": 3000, "end": True}]}]
        sc = {"schema": "rad-scenario/1", "id": name, "name": name, "limits": {"firmware_ms": 90000},
              "milestones": [dict(CONFIRMS, **({"ends": ends} if ends else {}))], "steps": steps}
        session = emulator.Session(emulator.find_tools(), str(self.put(name, data)), info["elf"], str(out), scenario=sc, end_tick=90000,
                                   wall_s=900, keep_flash=str(kept))
        result = session.start().wait()
        text = (out / "serial.log").read_text(errors="replace")
        events, moved, first = [], None, None
        for line in (out / "world.jsonl").read_text().splitlines() if (out / "world.jsonl").exists() else []:
            row = json.loads(line)
            if row["k"] == "e":
                events.append(f"{row['t']} ms {row['msg']}")
            elif row["k"] == "m":
                first = row["x"] if first is None else first
                if moved is None and row["x"] != first:
                    moved = row["t"]
        say(f"== {name}: {result.get('outcome')}, {result.get('tick')} ms of the firmware in {result.get('wall_s')} s; the carriage has moved at {moved} ms")
        for line in events[:12] + [row for row in text.splitlines() if re.search(r"RAD_ID \{|reset reason|Confirmed pending|confirm pending|Guru|abort\(\)", row)][:12]:
            say("   ", line[:400])
        if result.get("panic") or not events:
            say("    gdb:", "\n", "\n".join((out / "gdb.log").read_text(errors="replace").splitlines()[-30:]))
        return result, text, kept.read_bytes()

    def runs(self, text, info):
        """Whether `info` is the build that has started. Two tasks may write at once and tear the line, so its first eight digits have to do."""
        found = re.findall(r'RAD_ID \{.*?"build":"([0-9a-f]{8,40})', text)
        return bool(found) and all(info["sha"].startswith(build) for build in found)

    def updated(self, joined):
        """What an update leaves: the new program in the second slot, and an entry that says to start it, marked as new."""
        data = bytearray(joined)
        data[self.second:self.second + len(self.image)] = self.image
        data[RECORDS[1]:RECORDS[1] + 0x1000] = record(2, NEW)
        return bytes(data)

    def confirmed(self, data):
        for name in ("new", "new-again"):
            result, text, data = self.run(name, self.new, data)
            self.expect(name, "the new version runs and reaches the menu", self.runs(text, self.new) and result.get("finished") is True)
            self.expect(name, f"its mark is {marks(data)[1]}, expected {GOOD}", marks(data)[1] == GOOD)
            self.expect(name, f"it confirms itself now: {name == 'new'}", ("Confirmed pending OTA application" in text) is (name == "new"))

    def goes_back(self, name, data):
        result, text, data = self.run(name, self.old, data)
        self.expect(name, "the old version runs and reaches the menu", self.runs(text, self.old) and result.get("finished") is True)
        return data

    def cut(self, data):
        result, _, data = self.run("cut", self.new, data, "power gone before the confirmation")
        self.expect("cut", "the power went before the confirmation", result.get("outcome") == "power gone before the confirmation")
        self.expect("cut", f"the new version's mark is {marks(data)[1]}, expected {TRIED}", marks(data)[1] == TRIED)
        data = self.goes_back("back", data)
        self.expect("back", f"the new version's mark is {marks(data)[1]}, expected {GIVEN_UP}", marks(data)[1] == GIVEN_UP)
        self.goes_back("back-again", data)

    def half(self, data):
        data = bytearray(data)
        data[RECORDS[1]:RECORDS[1] + 0x1000] = b"\xff" * 0x1000
        self.goes_back("half-written", bytes(data))

    def guard(self, work, *args):
        try:
            work(*args)
        except Exception as error:  # noqa: BLE001 - one part must not take the others with it
            traceback.print_exc()
            self.problems.append(f"{work.__name__}: {type(error).__name__}: {error}")

    def all(self):
        result, text, joined = self.run("old", self.old, bytes(self.flash))
        self.expect("old", "the old version runs and reaches the menu", self.runs(text, self.old) and result.get("finished") is True)
        data = self.updated(joined)
        assert marks(data)[1] == NEW
        parts = [threading.Thread(target=self.guard, args=(work, data)) for work in (self.confirmed, self.cut, self.half)]
        [t.start() for t in parts], [t.join() for t in parts]
        say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
        return bool(self.problems)


if __name__ == "__main__":
    Path(sys.argv[4]).mkdir(parents=True, exist_ok=True)
    sys.exit(Release(*sys.argv[1:6]).all())
