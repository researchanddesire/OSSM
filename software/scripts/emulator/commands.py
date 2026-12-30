#!/usr/bin/env python3
"""commands.py <a build> <b build> <out>: the bench images of session 12 and their commands in the emulator, before they go to the rig.

`a` loads `b` out of the flash with its own code. `b` crashes before its first point, or when it is told to, and
`a` comes back and rests. Once `b` has forgotten where it came from, it stays after its third crash, and `a` comes back when the OSSM is switched
on. `note` tells what is kept, `wipe` erases it. Built on session 5's trial.py."""
import json
import sys
import threading
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import emulator  # noqa: E402
import trial  # noqa: E402
from trial import FILE, FIRST, GIVEN_UP, HOME, SECOND, marks, say, scenario  # noqa: E402

PANIC, SOFTWARE, POWER = 4, 3, 1
NOTE = "RAD_BENCH_NOTE"


class Commands(trial.Trial):
    def play(self, name, info, flash, sc, reason=POWER, wall_s=1500, rested=False):
        """One start. `reason`: what the chip would say about the restart before it. `rested`: with the word of a rest in its memory."""
        out, kept = self.out / name, self.out / f"{name}.flash"
        session = emulator.Session(emulator.find_tools(), str(flash), info["elf"], str(out), scenario=sc, end_tick=sc["limits"]["firmware_ms"],
                                   wall_s=wall_s, keep_flash=str(kept))
        session.config["stubs"].append(["esp_reset_reason", reason])
        if rested:
            session.config["stubs"].append(["restAgain::rested", 1])
        result = session.start().wait()
        text = (out / "serial.log").read_text(errors="replace")
        say(f"== {name}: {result.get('outcome')}, {result.get('tick')} ms of the firmware in {result.get('wall_s')} s; marks {marks(kept)}")
        rows = [line for line in text.splitlines() if line.startswith(("RAD_BENCH_", "RAD_ID")) or "NEW_VERSION" in line or "UPDATE" in line or "abort()" in line or "Guru" in line]
        rows += [line for line in (out / "gdb.log").read_text(errors="replace").splitlines() if "[bench]" in line or "[router]" in line]
        for line in rows[:60]:
            say("   ", line[:600])
        if not rows:
            say("    gdb:", "\n", "\n".join((out / "gdb.log").read_text(errors="replace").splitlines()[-40:]))
        return result, text, kept

    def noted(self, name, text, nth=-1, **expected):
        row = self.row(text, NOTE, nth)
        named = {self.known[0]: "a", self.known[1]: "b", "00000000": None}
        row = {key: named.get(value, value) if key in ("settled", "tried", "program", "other") else value for key, value in row.items()}
        self.expect(name, "note: " + ", ".join(f"{key} {row.get(key)}" for key in expected), bool(row) and all(row.get(key) == value for key, value in expected.items()))
        return row

    def ask(self, *more, after="menu", at=4000, end=2500):
        return [{"after": after, "do": [{"at": at, "bench": "note"}, *more, {"at": at + end, "end": True}]}]

    RESTS = [{"symbol": "pages::drawRestarted", "label": "rests"}]
    TOLD = [{"symbol": "ossmShowUpdateUndone", "label": "says what was undone"}]

    def prepare_all(self):
        flash = bytearray(Path(self.before["flash"]).read_bytes())
        assert SECOND + len(self.new) < FILE
        flash[FILE:FILE + len(self.new)] = self.new
        self.known = [image[0xB0:0xB4][::-1].hex() for image in (self.old, self.new)]
        source = self.out / "source.flash"
        source.write_bytes(flash)
        sc = scenario("join", [{"after": "menu", "do": [{"at": 3000, "join": HOME}]},
                               {"after": "network joined", "timeout_ms": 60000, "do": [{"at": 500, "bench": "note"}, {"at": 1200, "bench": "stack"}, {"at": 1900, "bench": "info"}, {"at": 4000, "end": True}]}])
        result, text, self.joined = self.play("join", self.before, source, sc)
        self.version = self.row(text, "RAD_ID").get("version")
        row = self.noted("join", text, program="a", tried="a", settled=None, step=2, failed=0, crashed=0, state="menu.idle", reset=POWER)
        self.expect("join", f"a home was asked for and refused: {row.get('homes')}", row.get("homes", 0) >= 1)

    def update_steps(self, *first, real=True):
        steps = self.update(self.version)
        orders = steps[0]["do"]
        kept = [order for order in orders if real or not str(order.get("bench", "")).startswith("real ")]
        steps[0]["do"] = [{"at": 100 + 100 * n, "bench": text} for n, text in enumerate(first)] + [dict(order, at=order["at"] + 100 * len(first)) for order in kept]
        return steps

    def load(self, name, flash, *first):
        sc = scenario(name, self.update_steps(*first), self.MARKS + [self.RESTART], 900000)
        result, text, kept = self.play(name, self.before, flash, sc)
        load = self.row(text, "RAD_BENCH_LOAD")
        self.expect(name, f"`a` loads `b` and restarts: {load.get('real')}", result.get("outcome") == self.RESTART["ends"] and load.get("real", {}).get("starts") == SECOND)
        self.expect(name, "the second slot holds the file", kept.read_bytes()[SECOND:SECOND + len(self.new)] == self.new)
        return kept

    def refused(self):
        """Without `real` the same offer is refused."""
        steps = self.update_steps(real=False)[:2] + [{"after": "update failed", "timeout_ms": 60000, "do": [{"at": 1500, "end": True}]}]
        result, text, _ = self.play("without-real", self.before, self.joined, scenario("without-real", steps, self.MARKS, 300000))
        self.expect("without-real", "refused", self.row(text, "RAD_BENCH_CHECK").get("error") == "update-refused" and not self.row(text, "RAD_BENCH_LOAD"))

    def early(self):
        """`b` crashes before its first point. This boot loader brings `a` back at once."""
        flash = self.load("load-early", self.joined, "early 1")
        result, text, flash = self.play("early", self.signed, flash, scenario("early", [], (), 60000))
        self.expect("early", "it crashes before its first point, and once", result.get("outcome") == "firmware panic" and "RAD_BENCH_CRASH early, 0 left" in text and "RAD_BENCH_HOME" not in text)
        steps = [{"after": "rests", "do": [{"at": 4000, "bench": "note"}, {"at": 12000, "bench": "note"}, {"at": 13000, "bench": "early 0"}, {"at": 14000, "end": True}]}]
        result, text, flash = self.play("early-back", self.before, flash, scenario("early-back", steps, self.RESTS), PANIC)
        self.noted("early-back", text, 0, program="a", other="b", tried="b", step=4, failed=0, crashed=2, shown=0, homes=0, state="menu.restarted", early=0, reset=PANIC)
        self.noted("early-back", text, 1, step=4, crashed=0, shown=0, homes=0, state="menu.restarted")
        self.expect("early-back", f"the boot loader has given it up: {marks(flash)}", marks(flash).get(SECOND) == GIVEN_UP)
        steps = [{"after": "says what was undone", "do": [{"at": 2500, "bench": "note"}, {"at": 3500, "bench": "wipe"}, {"at": 4500, "bench": "note"}, {"at": 5200, "bench": "stack"}, {"at": 6000, "end": True}]}]
        result, text, flash = self.play("early-again", self.before, flash, scenario("early-again", steps, self.TOLD))
        row = self.noted("early-again", text, 0, tried="b", step=4, crashed=0, shown=1, state="update.failed")
        self.expect("early-again", f"it would home: {row.get('homes')}", row.get("homes", 0) >= 1)
        self.expect("early-again", "`wipe` erases it", self.row(text, "RAD_BENCH_WIPED") == {"done": True, "left": False})
        self.noted("early-again", text, 1, has=False)

    def told(self):
        """`b` crashes when it is told to, three times."""
        flash = self.load("load", self.joined)
        beside = threading.Thread(target=self.guard, args=(self.unknown, flash))
        beside.start()
        for number in (1, 2, 3):
            name, first = f"crash-{number}", number == 1
            steps = [{"after": "menu" if first else "rests", "do": [{"at": 3000, "bench": "note"}, {"at": 4500, "bench": "crash abort"}, {"at": 9000, "end": True}]}]
            result, text, flash = self.play(name, self.signed, flash, scenario(name, steps, () if first else self.RESTS), POWER if first else PANIC)
            self.noted(name, text, program="b", other="a", tried="b", settled="a", step=2, failed=number - 1, crashed=int(not first), state="menu.idle" if first else "menu.restarted")
            self.expect(name, "`crash abort` ends it", result.get("outcome") == "firmware panic" and "RAD_BENCH_CRASH abort" in text)
        result, text, flash = self.play("goes-back", self.signed, flash, scenario("goes-back", [], [self.RESTART], 60000), PANIC)
        back = self.row(text, "RAD_BENCH_BACK")
        self.expect("goes-back", f"the fourth start brings `a` back: {back}", result.get("outcome") == self.RESTART["ends"] and back.get("can") is True and marks(flash).get(FIRST) == 2)
        steps = [{"after": "rests", "do": [{"at": 3000, "bench": "note"}, {"at": 4500, "end": True}]}]
        result, text, flash = self.play("back", self.before, flash, scenario("back", steps, self.RESTS), 3)
        self.noted("back", text, program="a", other="b", tried="b", step=4, failed=3, crashed=3, homes=0, state="menu.restarted", reset=3)
        beside.join()

    def unknown(self, flash):
        """`b` forgets where it came from, and crashes three times after that."""
        steps = [{"after": "menu", "do": [{"at": 3000, "bench": "note"}, {"at": 4000, "bench": "wipe"}, {"at": 5000, "bench": "note"}, {"at": 6000, "end": True}]}]
        result, text, flash = self.play("forgets", self.signed, flash, scenario("forgets", steps, ()))
        self.noted("forgets", text, 0, program="b", settled="a", tried="b", step=2, failed=0)
        self.noted("forgets", text, 1, has=False)
        for number in (1, 2, 3):
            name, first = f"unknown-{number}", number == 1
            steps = [{"after": "menu" if first else "rests", "do": [{"at": 3000, "bench": "note"}, {"at": 4500, "bench": "crash abort"}, {"at": 9000, "end": True}]}]
            result, text, flash = self.play(name, self.signed, flash, scenario(name, steps, () if first else self.RESTS), POWER if first else PANIC)
            self.noted(name, text, program="b", other="a", tried="b", settled=None, step=2, failed=number - 1, crashed=int(not first), state="menu.idle" if first else "menu.restarted")
            self.expect(name, "`crash abort` ends it", result.get("outcome") == "firmware panic" and "RAD_BENCH_CRASH abort" in text)
        steps = [{"after": "rests", "do": [{"at": 4000, "bench": "note"}, {"at": 5000, "end": True}]}]
        result, text, flash = self.play("unknown-stays", self.signed, flash, scenario("unknown-stays", steps, self.RESTS), PANIC)
        self.noted("unknown-stays", text, program="b", tried="b", settled=None, step=2, failed=3, crashed=1, homes=0, state="menu.restarted", reset=PANIC)
        steps = [{"after": "rests", "do": [{"at": 4000, "bench": "note"}, {"at": 12000, "bench": "note"}, {"at": 13000, "end": True}]}]
        result, text, flash = self.play("unknown-asked", self.signed, flash, scenario("unknown-asked", steps, self.RESTS), SOFTWARE, rested=True)
        self.noted("unknown-asked", text, 0, program="b", tried="b", settled=None, step=2, failed=3, crashed=1, homes=0, state="menu.restarted", reset=SOFTWARE)
        self.noted("unknown-asked", text, 1, failed=3, crashed=0, homes=0, state="menu.restarted")
        result, text, flash = self.play("unknown-back", self.signed, flash, scenario("unknown-back", [], [self.RESTART], 60000))
        self.expect("unknown-back", f"switched on, it brings `a` back: {self.row(text, 'RAD_BENCH_BACK')}", result.get("outcome") == self.RESTART["ends"] and marks(flash).get(FIRST) == 2)
        steps = [{"after": "rests", "do": [{"at": 4000, "bench": "note"}, {"at": 12000, "bench": "note"}, {"at": 13000, "end": True}]}]
        result, text, flash = self.play("unknown-a", self.before, flash, scenario("unknown-a", steps, self.RESTS), SOFTWARE)
        self.noted("unknown-a", text, 0, program="a", other="b", tried="a", settled=None, step=3, failed=0, crashed=2, homes=0, state="menu.restarted", reset=SOFTWARE)
        self.noted("unknown-a", text, 1, step=3, crashed=0, homes=0)

    def all(self):
        self.out.mkdir(parents=True, exist_ok=True)
        say(f"a {self.before['sha'][:8]}, {len(self.old)} bytes; b {self.signed['sha'][:8]}, {len(self.new)} bytes")
        self.prepare_all()
        threads = [threading.Thread(target=self.guard, args=(work,)) for work in (self.refused, self.early, self.told)]
        [t.start() for t in threads], [t.join() for t in threads]
        say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
        return bool(self.problems)


if __name__ == "__main__":
    sys.exit(Commands(*sys.argv[1:4]).all())
