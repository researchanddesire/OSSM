#!/usr/bin/env python3
"""trial.py <before build> <signed build> <out> [<boot loader>]: one whole update from the image `before` to the image `signed`, in the emulator.

Both are bench images (they never home). The file of `signed` lies in a part of the flash that nothing uses. `before` checks an offer for
it, loads it from there with its own code, writes the second program slot with it, makes that slot the one to start, and restarts. Then
the emulator starts what lies in the flash now, with the symbols of `signed`. Three more: a file with one wrong byte, the power gone in
the middle of the load, the power gone after the restart but before the new image confirms itself.

With a <boot loader> (a bootloader.bin) that one starts everything, not the one of `before`. A boot loader that knows the way back marks a new
image as "being tried" at its first start. The image then has to confirm itself, or the next start is the old one's. A boot loader without it
leaves the mark at "new", and the new image stays. WAY_BACK=yes or no says what this one has to do.
"""
import hashlib
import json
import os
import re
import shutil
import struct
import sys
import threading
import traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build as builder  # noqa: E402
import emulator  # noqa: E402

FIRST, SECOND, FILE = 0x10000, 0x790000, 0xA00000
RECORD = slice(0xE000, 0x10000)
LOADER = slice(0x1000, 0x8000)
NEW, TRIED, GOOD, GIVEN_UP = 0, 1, 2, 4       # what the start record says about a slot
STORAGE = "https://acjajruwevyyatztbkdf.supabase.co/storage/v1/object/public/ossm-firmware/releases/"
HOME = ["Home", "correct horse"]
say_lock = threading.Lock()


def say(*words):
    with say_lock:
        print(*words, flush=True)


def marks(flash):
    """What the start record says about the slots: {address: mark}."""
    data, found = flash.read_bytes()[RECORD], {}
    for at in (0, 0x1000):
        number, mark = struct.unpack_from("<I20xI", data, at)
        if number != 0xFFFFFFFF:
            found[(FIRST, SECOND)[(number - 1) % 2]] = mark if mark != 0xFFFFFFFF else None
    return found


def scenario(name, steps, milestones=(), firmware_ms=120000):
    return {"schema": "rad-scenario/1", "id": name, "name": name, "routers": {HOME[0]: HOME[1]}, "limits": {"firmware_ms": firmware_ms},
            "milestones": list(milestones), "steps": steps}


class Trial:
    def __init__(self, before, signed, out, loader=None):
        self.loader = Path(loader).read_bytes() if loader else None
        self.way_back = os.environ["WAY_BACK"] == "yes"
        self.before, self.signed, self.out = builder.load(before), builder.load(signed), Path(out)
        self.new = self.image(self.signed)
        self.old = self.image(self.before)
        self.problems = []

    @staticmethod
    def image(info):
        """The program in the first slot of a build's flash image: as long as its header says."""
        data = Path(info["flash"]).read_bytes()[FIRST:SECOND]
        at = 24
        for _ in range(data[1]):
            at += 8 + struct.unpack_from("<I", data, at + 4)[0]
        end = ((at + 16) & ~15) + 32
        assert hashlib.sha256(data[:end - 32]).digest() == data[end - 32:end], "not a sealed image"
        return data[:end]

    def run(self, name, info, flash, sc, wall_s=1500):
        out = self.out / name
        kept = self.out / f"{name}.flash"
        session = emulator.Session(emulator.find_tools(), str(flash), info["elf"], str(out), scenario=sc, end_tick=sc["limits"]["firmware_ms"],
                                   wall_s=wall_s, keep_flash=str(kept))
        result = session.start().wait()
        text = (out / "serial.log").read_text(errors="replace")
        rows = [line for line in text.splitlines() if re.match(r"RAD_BENCH_|RAD_ID \{", line) or re.search(
            r"UPDATE|Confirmed pending|ARTIFACT|abort\(\)|Guru|rst:|Rolled|rollback|boot: ", line)]
        say(f"== {name}: {result.get('outcome')}, {result.get('tick')} ms of the firmware in {result.get('wall_s')} s")
        for line in rows[:60]:
            say("   ", line[:700])
        if result.get("panic") or not rows:
            say("    panic:", result.get("panic_bt"), "\n", "\n".join((out / "gdb.log").read_text(errors="replace").splitlines()[-40:]))
        return result, text, kept

    def row(self, text, word, nth=-1):
        found = re.findall(rf"^{word} (\{{.*\}})\s*$", text, re.M)
        return json.loads(found[nth]) if found else {}

    def expect(self, name, what, right):
        say(f"   {'OK ' if right else 'NOT'} {name}: {what}")
        if not right:
            self.problems.append(f"{name}: {what}")

    def offer(self, version):
        release = "1.0.86" if version != "1.0.86" else "1.0.87"
        body = dict(protocolVersion=1, shouldUpdate=True, updateAvailable=True, reason="update-available", reportedTrack="staging",
                    assignedTrack="staging", trackChanged=False, firmwareOrigin="official", currentProvenance=None, currentVersion=version,
                    targetVersion=release, nextHopVersion=release, nextCheckSeconds=60,
                    update=dict(provenance=None, releaseId="00000000-0000-4000-8000-000000000001", buildSha=self.signed["sha"], kind="firmware",
                                publishedAt="2026-12-28T00:00:00.000Z",
                                artifacts=[dict(role="application", url=f"{STORAGE}{release}/{self.signed['sha']}/v2/firmware.bin",
                                                sha256=hashlib.sha256(self.new).hexdigest(), sizeBytes=len(self.new), installOrder=1)]))
        return json.dumps(body, separators=(",", ":"))

    def update(self, version):
        """The steps of an update: the offer, the row Update in the menu, the page, the confirmation."""
        text = self.offer(version)
        pieces = ["o"] + ["o " + text[at:at + 160] for at in range(0, len(text), 160)] + ["oo", "offline", f"real {FILE:x}", "starts"]
        orders = [{"at": 200 + 150 * n, "bench": piece} for n, piece in enumerate(pieces)]
        then = 400 + 150 * len(pieces)
        return [{"after": "network joined", "timeout_ms": 60000,
                 "do": orders + [{"at": then, "encoder_ramp": {"steps": 4, "each": 6, "every_ms": 300}},
                                 {"at": then + 2500, "press": 120, "retry_until": "check starts"}]},
                {"after": "check starts", "timeout_ms": 90000},
                {"after": "offered", "timeout_ms": 30000, "do": [{"at": 2000, "press": 120, "retry_until": "install starts"}]},
                {"after": "install starts", "timeout_ms": 600000}]

    MARKS = [{"symbol": "ossmStartUpdate", "label": "check starts"}, {"symbol": "ossmDrawUpdateAvailable", "label": "offered"},
             {"symbol": "ossmStartInstall", "label": "install starts"}, {"symbol": "ossmDrawUpdateFailed", "label": "update failed"}]
    RESTART = {"symbol": "esp_restart", "label": "restart", "ends": "the restart after the update"}
    LAST = [{"after": "update failed", "do": [{"at": 500, "bench": "starts"}, {"at": 2500, "end": True}]}]

    def prepare(self):
        """`before` gets on a network. Its flash is the base of all the others."""
        flash = bytearray(Path(self.before["flash"]).read_bytes())
        assert SECOND + len(self.new) < FILE, "the file would lie under the slot's new program"
        flash[FILE:FILE + len(self.new)] = self.new
        if self.loader:
            assert self.loader[0] == 0xE9 and len(self.loader) <= LOADER.stop - LOADER.start, "not a boot loader"
            flash[LOADER] = self.loader.ljust(LOADER.stop - LOADER.start, b"\xff")
        self.source = self.out / "source.flash"
        self.source.write_bytes(flash)
        sc = scenario("join", [{"after": "menu", "do": [{"at": 3000, "join": HOME}]},
                               {"after": "network joined", "timeout_ms": 60000, "do": [{"at": 500, "bench": "starts"}, {"at": 4000, "end": True}]}])
        result, text, self.joined = self.run("join", self.before, self.source, sc)
        found, starts = self.row(text, "RAD_ID"), self.row(text, "RAD_BENCH_STARTS")
        self.expect("join", f"`before` {found.get('version')} runs from the first slot", starts.get("runs") == FIRST and result.get("finished"))
        self.version = found["version"]

    def good(self):
        sc = scenario("update", self.update(self.version), self.MARKS + [self.RESTART], 900000)
        result, text, flash = self.run("update", self.before, self.joined, sc)
        check, load = self.row(text, "RAD_BENCH_CHECK"), self.row(text, "RAD_BENCH_LOAD")
        self.expect("update", "the check accepted the offer", check.get("error") == "")
        real = load.get("real", {})
        self.expect("update", "the second slot is the one to start", load.get("ok") is True and real.get("done") is True and real.get("starts") == SECOND)
        data = flash.read_bytes()
        self.expect("update", "the second slot holds the file", data[SECOND:SECOND + len(self.new)] == self.new)
        self.expect("update", "the first slot is unchanged", data[FIRST:FIRST + len(self.old)] == self.old)
        self.expect("update", "it restarts", result.get("outcome") == self.RESTART["ends"])
        self.expect("update", f"the new image is marked as new: {marks(flash)}", marks(flash).get(SECOND) == NEW)
        both = [threading.Thread(target=self.guard, args=(work, flash)) for work in (self.starts, self.interrupted)]
        [t.start() for t in both], [t.join() for t in both]

    def starts(self, flash):
        """The new image starts, and starts once more."""
        for name in ("new-image", "new-image-again"):
            flash = self.new_starts(name, flash)

    def new_starts(self, name, flash):
        sc = scenario(name, [{"after": "menu", "do": [{"at": 6000, "bench": "starts"}, {"at": 12000, "end": True}]}])
        result, text, flash = self.run(name, self.signed, flash, sc, 600)
        row, want = self.row(text, "RAD_BENCH_STARTS"), GOOD if self.way_back else NEW
        self.expect(name, f"the new image runs from the second slot, its mark is {row.get('state')}, expected {want}",
                    row.get("runs") == SECOND and row.get("starts") == SECOND and row.get("state") == want and marks(flash).get(SECOND) == want)
        self.expect(name, "it reaches the menu", result.get("finished") is True)
        self.expect(name, "it is the new build", self.row(text, "RAD_ID").get("build", "") in self.signed["sha"] and bool(self.row(text, "RAD_ID").get("build")))
        if name == "new-image":
            self.expect(name, f"it confirms itself: {self.way_back}", ("Confirmed pending OTA application" in text) is self.way_back)
        return flash

    def interrupted(self, flash):
        """The power goes before the new image has confirmed itself. With the way back the old one starts then, and can update once more."""
        sc = scenario("unconfirmed", [], [{"symbol": "ossmConfirmRunningImage", "label": "confirms", "ends": "power gone before the confirmation"}])
        result, _, flash = self.run("unconfirmed", self.signed, flash, sc, 600)
        self.expect("unconfirmed", "the power went before the confirmation", result.get("outcome") == "power gone before the confirmation")
        self.expect("unconfirmed", f"the new image is marked as {'being tried' if self.way_back else 'new'}: {marks(flash)}",
                    marks(flash).get(SECOND) == (TRIED if self.way_back else NEW))
        if not self.way_back:
            self.new_starts("stays", flash)
            return
        back = self.old_starts("back", flash)
        self.expect("back", f"the new image is given up: {marks(back)}", marks(back).get(SECOND) == GIVEN_UP)
        sc = scenario("second-try", self.update(self.version), self.MARKS + [self.RESTART], 900000)
        result, text, flash = self.run("second-try", self.before, back, sc)
        self.expect("second-try", "the old one updates once more", result.get("outcome") == self.RESTART["ends"] and marks(flash).get(SECOND) == NEW)
        self.new_starts("second-try-starts", flash)

    def old_starts(self, name, flash):
        sc = scenario(name, [{"after": "menu", "do": [{"at": 6000, "bench": "starts"}, {"at": 9000, "end": True}]}])
        result, text, kept = self.run(name, self.before, flash, sc, 600)
        row = self.row(text, "RAD_BENCH_STARTS")
        self.expect(name, "the old image runs from the first slot", row.get("runs") == FIRST and row.get("starts") == FIRST and result.get("finished") is True)
        return kept

    def wrong(self):
        flash = bytearray(self.joined.read_bytes())
        flash[FILE + len(self.new) // 2] ^= 1
        base = self.out / "wrong-base.flash"
        base.write_bytes(flash)
        sc = scenario("wrong-byte", self.update(self.version) + self.LAST, self.MARKS + [self.RESTART], 900000)
        result, text, kept = self.run("wrong-byte", self.before, base, sc)
        real = self.row(text, "RAD_BENCH_LOAD").get("real", {})
        self.expect("wrong-byte", "the load ends as a failure", result.get("finished") is True and real.get("done") is False)
        self.expect("wrong-byte", "the start record is unchanged", kept.read_bytes()[RECORD] == bytes(flash[RECORD]))
        self.old_starts("after-wrong-byte", kept)

    def cut(self):
        gone = {"symbol": "_ZN5bench6Thrown5writeEPhj", "label": "piece", "nth": len(self.new) // 2048, "ends": "power gone in the load"}
        sc = scenario("cut", self.update(self.version), self.MARKS + [gone], 900000)
        result, _, kept = self.run("cut", self.before, self.joined, sc)
        self.expect("cut", "the power went in the middle of the load", result.get("outcome") == gone["ends"])
        self.old_starts("after-cut", kept)

    def guard(self, work, *args):
        try:
            work(*args)
        except Exception as error:  # noqa: BLE001 - one trial must not take the others with it
            traceback.print_exc()
            self.problems.append(f"{work.__name__}: {type(error).__name__}: {error}")

    def all(self):
        self.out.mkdir(parents=True, exist_ok=True)
        say(f"boot loader: {f'{len(self.loader)} bytes, SHA-256 {hashlib.sha256(self.loader).hexdigest()}' if self.loader else 'of the build'}; "
            f"with the way back: {self.way_back}")
        say(f"before {self.before['sha'][:8]}, {len(self.old)} bytes; signed {self.signed['sha'][:8]}, {len(self.new)} bytes")
        self.prepare()
        threads = [threading.Thread(target=self.guard, args=(work,)) for work in (self.good, self.wrong, self.cut)]
        [t.start() for t in threads], [t.join() for t in threads]
        say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
        return bool(self.problems)


if __name__ == "__main__":
    sys.exit(Trial(*sys.argv[1:5]).all())
