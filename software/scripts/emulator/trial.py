#!/usr/bin/env python3
"""trial.py <before build> <signed build> <out>: one whole update from the image `before` to the image `signed`, in the emulator.

Both are bench images (they never home). The file of `signed` lies in a part of the flash that nothing uses. `before` checks an offer for
it, loads it from there with its own code, writes the second program slot with it, makes that slot the one to start, and restarts. Then
the emulator starts what lies in the flash now, with the symbols of `signed`. Three more: a file with one wrong byte, the power gone in
the middle of the load, the power gone after the restart but before the new image confirms itself.
"""
import hashlib
import json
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
STORAGE = "https://acjajruwevyyatztbkdf.supabase.co/storage/v1/object/public/ossm-firmware/releases/"
HOME = ["Home", "correct horse"]
say_lock = threading.Lock()


def say(*words):
    with say_lock:
        print(*words, flush=True)


def scenario(name, steps, milestones=(), firmware_ms=120000):
    return {"schema": "rad-scenario/1", "id": name, "name": name, "routers": {HOME[0]: HOME[1]}, "limits": {"firmware_ms": firmware_ms},
            "milestones": list(milestones), "steps": steps}


class Trial:
    def __init__(self, before, signed, out):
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

    def run(self, name, info, flash, sc, wall_s=7200):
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
        both = [threading.Thread(target=self.guard, args=(work, flash)) for work in (self.starts, self.interrupted)]
        [t.start() for t in both], [t.join() for t in both]

    def starts(self, flash):
        sc = scenario("new-image", [{"after": "menu", "do": [{"at": 6000, "bench": "starts"}, {"at": 12000, "end": True}]}])
        result, text, _ = self.run("new-image", self.signed, flash, sc)
        row = self.row(text, "RAD_BENCH_STARTS")
        self.expect("new-image", "the new image runs from the second slot and has confirmed itself", row.get("runs") == SECOND and row.get("state") == 2)
        self.expect("new-image", "it reaches the menu", result.get("finished") is True)
        self.expect("new-image", "it is the build of #177", self.row(text, "RAD_ID").get("build", "") in self.signed["sha"] and bool(self.row(text, "RAD_ID").get("build")))

    def interrupted(self, flash):
        """The power goes before the new image has confirmed itself: the loader goes back to the old one."""
        sc = scenario("unconfirmed", [], [{"symbol": "ossmConfirmRunningImage", "label": "confirms", "ends": "power gone before the confirmation"}])
        result, _, flash = self.run("unconfirmed", self.signed, flash, sc)
        self.expect("unconfirmed", "the power went before the confirmation", result.get("outcome") == "power gone before the confirmation")
        self.old_starts("back", flash)

    def old_starts(self, name, flash):
        sc = scenario(name, [{"after": "menu", "do": [{"at": 6000, "bench": "starts"}, {"at": 9000, "end": True}]}])
        result, text, _ = self.run(name, self.before, flash, sc)
        row = self.row(text, "RAD_BENCH_STARTS")
        self.expect(name, "1.0.85's code runs from the first slot", row.get("runs") == FIRST and result.get("finished") is True)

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
        say(f"before {self.before['sha'][:8]}, {len(self.old)} bytes; signed {self.signed['sha'][:8]}, {len(self.new)} bytes")
        self.prepare()
        threads = [threading.Thread(target=self.guard, args=(work,)) for work in (self.good, self.wrong, self.cut)]
        [t.start() for t in threads], [t.join() for t in threads]
        say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
        return bool(self.problems)


if __name__ == "__main__":
    sys.exit(Trial(*sys.argv[1:4]).all())
