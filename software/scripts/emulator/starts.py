#!/usr/bin/env python3
"""starts.py <builds folder> <env> <loader of> <out> name=commit ...

The first starts of a new version in the emulator, one after the other, each on the flash that the one before left. Builds by name:

  old     the version on the board
  base    the branch before, only for the time to the first step
  new     the new version
  early   the new version with a crash before its first point
  late    the new version with a crash 14 s after the start
  mode    the new version with a crash 8 s after somebody has started a mode

Every start is done by the boot loader of the build <loader of>. A restart ends a run, so the next one starts from the power on. After a
crash the firmware's question why it restarted is answered with "a crash" (esp_reset_reason), as the chip would. After a restart that a
remote asked for out of a rest it is answered with "by software", and the word in memory (restAgain) is there, which no run hands on.
"""
import hashlib
import json
import os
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
import storage  # noqa: E402

FIRST, SECOND = 0x10000, {"production-4mb": 0x1F0000, "production": 0x790000}
RECORDS = (0xE000, 0xF000)
LOADER = slice(0x1000, 0x8000)
UNSET, NEW, TRIED, GOOD, GIVEN_UP = 0xFFFFFFFF, 0, 1, 2, 4
STARTED, REACHED, ALONE, BACK = 1, 2, 3, 4      # VersionTrial::Step
CRASHED, SENT_BACK = 1, 2                       # what the note says nobody has seen yet
BY_SOFTWARE, PANIC = 3, 4                       # ESP_RST_SW, ESP_RST_PANIC
MILESTONES = [
    {"symbol": "newVersion::begin", "label": "looks at its trial"},
    {"symbol": "initBoard", "label": "sets the board up"},
    {"symbol": "ossmConfirmRunningImage", "label": "first point"},
    {"symbol": "newVersion::settle", "label": "settles"},
    {"symbol": "pages::drawRestarted", "label": "rests"},
    {"symbol": "ossmShowUpdateUndone", "label": "says what was undone"},
    {"symbol": "esp_restart", "label": "restarts by itself", "ends": "restarted by itself"},
]
lock = threading.Lock()


def say(*words):
    with lock:
        print(*words, flush=True)


def check(number):
    return zlib.crc32(struct.pack("<I", number), 0xFFFFFFFF)


def record(number, mark):
    return (struct.pack("<I", number) + b"\xff" * 20 + struct.pack("<II", mark, check(number))).ljust(0x1000, b"\xff")


def entries(data):
    """[(number, mark)] of the start record's two entries, None for one that says nothing."""
    found = []
    for at in RECORDS:
        number, mark, crc = struct.unpack_from("<I20xII", data, at)
        found.append((number, mark) if number not in (0, 0xFFFFFFFF) and crc == check(number) else None)
    return found


def mark(data, slot):
    marks = {(entry[0] - 1) % 2: entry[1] for entry in entries(data) if entry}
    return marks.get(slot)


def program(data):
    data, at = data[FIRST:], 24
    for _ in range(data[1]):
        at += 8 + struct.unpack_from("<I", data, at + 4)[0]
    end = ((at + 16) & ~15) + 32
    assert hashlib.sha256(data[:end - 32]).digest() == data[end - 32:end], "not a sealed image"
    return data[:end]


def identity(image):
    """The eight bytes by which the firmware knows a program: esp_app_desc_t's checksum of the ELF."""
    assert struct.unpack_from("<I", image, 32)[0] == 0xABCD5432, "no description in the image"
    return struct.unpack_from("<Q", image, 32 + 144)[0]


def stored(data):
    """{(namespace, key): value} of what the settings' partition holds."""
    names, found, blobs = {}, {}, {}
    rows = []
    for at in range(storage.AT, storage.AT + storage.SIZE, 4096):
        page = data[at:at + 4096]
        if struct.unpack_from("<I", page, 0)[0] == 0xFFFFFFFF:
            continue
        i = 0
        while i < 126:
            if (page[32 + i // 4] >> 2 * (i % 4)) & 3 != 2:
                i += 1
                continue
            line = page[64 + 32 * i:96 + 32 * i]
            space, kind, lines, chunk = line[0], line[1], max(line[2], 1), line[3]
            key = line[8:24].split(b"\0")[0].decode(errors="replace")
            rows.append((space, kind, chunk, key, line[24:32], page[96 + 32 * i:64 + 32 * (i + lines)]))
            i += lines
    for space, kind, _, key, value, _ in rows:
        if space == 0 and kind == 1:
            names[value[0]] = key
    for space, kind, chunk, key, value, more in rows:
        if space == 0 or kind == 0x48:
            continue
        name = (names.get(space, space), key)
        if kind in (0x42, 0x41, 0x21):
            blobs.setdefault(name, {})[chunk] = more[:struct.unpack_from("<H", value)[0]]
        else:
            found[name] = value
    found.update({name: b"".join(parts[k] for k in sorted(parts)) for name, parts in blobs.items()})
    return found


def note(data):
    value = stored(data).get(("newVersion", "trial"))
    if value is None:
        return None
    settled, tried, name, step, failed, crashed, shown = struct.unpack("<QQ12sBBBB", value)
    return {"settled": settled, "tried": tried, "name": name.split(b"\0")[0].decode(), "step": step, "failed": failed, "crashed": crashed, "shown": shown}


class Starts:
    def __init__(self, folder, env, loader, out, builds):
        self.out, self.problems = Path(out), []
        self.info = {name: builder.load(f"{folder}/{commit[:12]}-{env}") for name, commit in builds.items()}
        self.at = (FIRST, SECOND[env])
        self.image = {name: program(Path(info["flash"]).read_bytes()) for name, info in self.info.items()}
        self.id = {name: identity(image) for name, image in self.image.items()}
        size = 4 << 20 if env == "production-4mb" else 16 << 20
        flash = bytearray(Path(self.info["old"]["flash"]).read_bytes()[:size])
        flash[LOADER] = Path(self.info[loader]["flash"]).read_bytes()[LOADER]
        flash[storage.AT:storage.AT + storage.SIZE] = b"\xff" * storage.SIZE
        flash[storage.AT:storage.AT + 4096] = storage.page("drawnPattern", "slot4_0", storage.drawing())
        self.flash = bytes(flash)
        own = bytes(flash[LOADER]).rstrip(b"\xff")
        say(f"{env}, boot loader of `{loader}`: {len(own)} bytes, {hashlib.sha256(own).hexdigest()[:8]}")
        for name in builds:
            say(f"  {name}: {self.info[name]['sha'][:8]}, {len(self.image[name])} bytes, known as {self.id[name]:016x}")

    def expect(self, name, what, right):
        say(f"   {'OK ' if right else 'NOT'} {name}: {what}")
        if not right:
            self.problems.append(f"{name}: {what}")

    def install(self, data, build, slot):
        """What an update leaves: the program in the other slot, and an entry that says to start it, marked as new."""
        data = bytearray(data)
        data[self.at[slot]:self.at[slot] + len(self.image[build])] = self.image[build]
        highest = max([entry[0] for entry in entries(data) if entry] + [0])
        number = highest + 1
        while (number - 1) % 2 != slot:
            number += 1
        keep = [entry[0] if entry else 0 for entry in entries(data)]
        at = RECORDS[keep.index(min(keep))]
        data[at:at + 0x1000] = record(number, NEW)
        return bytes(data)

    def start(self, name, build, data, steps, crashed=False, asked=False, limit=60000):
        """One start of `data`, which should bring up `build`. Returns a dictionary with what was seen, and the flash afterwards."""
        out, kept, path = self.out / name, self.out / f"{name}.flash", self.out / f"{name}.in"
        path.write_bytes(data)
        info = self.info[build]
        sc = {"schema": "rad-scenario/1", "id": name, "name": name, "limits": {"firmware_ms": limit}, "milestones": MILESTONES, "steps": steps}
        session = emulator.Session(emulator.find_tools(), str(path), info["elf"], str(out), scenario=sc, end_tick=limit, wall_s=2400, keep_flash=str(kept))
        if crashed:
            session.config["stubs"].append(["esp_reset_reason", PANIC])
        if asked:
            session.config["stubs"] += [["esp_reset_reason", BY_SOFTWARE], ["restAgain::rested", 1]]
        result = session.start().wait()
        text = (out / "serial.log").read_text(errors="replace")
        events, times, moved, first, at, last = [], {}, None, None, None, None
        for line in (out / "world.jsonl").read_text().splitlines() if (out / "world.jsonl").exists() else []:
            row = json.loads(line)
            if row["k"] == "e":
                events.append(f"{row['t']} ms {row['msg']}")
                times.setdefault(row["msg"], row["t"])
            elif row["k"] == "m":
                first = row["x"] if first is None else first
                if moved is None and row["x"] != first:
                    moved = row["t"]
                if at is not None and row["x"] != at:
                    last = row["t"]
                at = row["x"]
        after = kept.read_bytes()
        found = re.findall(r'RAD_ID \{.*?"build":"([0-9a-f]{8,40})', text)
        seen = {"outcome": result.get("outcome"), "finished": result.get("finished") is True, "moved": moved, "last": last, "times": times, "data": after, "text": text,
                "right": all(info["sha"].startswith(b) for b in found), "said": bool(found), "note": note(after),
                "marks": [mark(after, 0), mark(after, 1)]}
        shown = {k: v for k, v in (seen["note"] or {}).items() if k not in ("settled", "tried")}
        named = {number: which for which, number in self.id.items()}
        if seen["note"]:
            shown.update({k: named.get(seen["note"][k], hex(seen["note"][k])) for k in ("settled", "tried")})
        say(f"== {name} ({build}): {seen['outcome']}, {result.get('tick')} ms of the firmware in {result.get('wall_s')} s; moved at {moved} ms; "
            f"marks {seen['marks']}; note {shown or None}")
        for line in events[:14] + [row for row in text.splitlines() if "NEW_VERSION" in row][:6]:
            say("   ", line[:300])
        if not events:
            say("    gdb:", "\n", "\n".join((out / "gdb.log").read_text(errors="replace").splitlines()[-30:]))
        path.unlink()
        kept.unlink()
        return seen

    # -- one kind of start each -------------------------------------------------------------------------------------------------------------
    MENU = [{"after": "menu", "do": [{"at": 1500, "end": True}]}]
    LONG = [{"after": "menu", "do": [{"at": 112000, "end": True}]}]

    def took(self, which, seen):
        times = seen["times"]
        say(f"   times, {which}: trial {times.get('looks at its trial')} ms, board {times.get('sets the board up')} ms, first point {times.get('first point')} ms, "
            f"home {times.get('homing pass 1')} ms, moved {seen['moved']} ms")

    def runs(self, name, build, data, steps=None, **more):
        """It comes to its menu, or to the end of `steps`."""
        seen = self.start(name, build, data, steps or self.MENU, **more)
        self.expect(name, f"`{build}` runs and gets there", seen["right"] and seen["said"] and seen["finished"])
        return seen

    def crashes(self, name, build, data, steps=(), **more):
        seen = self.start(name, build, data, list(steps), **more)
        self.expect(name, f"`{build}` runs and crashes", seen["right"] and seen["outcome"] == "firmware panic")
        return seen

    def goes(self, name, build, data, slot, crashed=True, failed=3):
        """`build` has failed three times: this start brings the other program, in `slot`, back."""
        seen = self.start(name, build, data, [], crashed=crashed)
        self.expect(name, "it goes back before anything else", seen["outcome"] == "restarted by itself" and seen["moved"] is None and "first point" not in seen["times"])
        self.expect(name, f"the other slot starts next, marked as good: {seen['marks']}", seen["marks"][slot] == GOOD and self.next(seen["data"]) == slot)
        self.noted(name, seen, tried=build, step=BACK, failed=failed)
        return seen

    @staticmethod
    def next(data):
        startable = [entry[0] for entry in entries(data) if entry and entry[1] not in (3, 4)]
        return (max(startable) - 1) % 2 if startable else 0

    def noted(self, start, seen, **expected):
        have = seen["note"] or {}
        expected = {k: self.id[v] if k in ("settled", "tried") and v else v or 0 for k, v in expected.items()}
        self.expect(start, "the note is " + ", ".join(f"{k} {have.get(k)}" for k in expected), all(have.get(k) == v for k, v in expected.items()))

    # -- the orders of starts ---------------------------------------------------------------------------------------------------------------
    def stays(self, data):
        """A good version stays and settles. Then two others that crash late, one after the other, bring it back."""
        seen = self.runs("new-1", "new", self.install(data, "new", 1), self.LONG, limit=150000)
        self.took("its first start", seen)
        self.expect("new-1", f"it homes by itself, at {seen['moved']} ms", seen["moved"] is not None)
        self.expect("new-1", f"its mark: {seen['marks'][1]}", seen["marks"][1] in (GOOD, NEW))
        self.expect("new-1", "it says that it has settled", "has settled" in seen["text"])
        self.noted("new-1", seen, settled="new", tried=None, step=0, failed=0)
        before = stored(seen["data"])
        seen = self.runs("new-2", "new", seen["data"])
        self.expect("new-2", "its note stays as it is", stored(seen["data"]).get(("newVersion", "trial")) == before.get(("newVersion", "trial")))
        self.took("settled", seen)
        beside = threading.Thread(target=self.guard, args=(self.early_after, seen["data"]))
        beside.start()
        for turn in ("a", "b"):
            seen = self.late(turn, seen["data"])
        beside.join()

    def late(self, turn, data):
        press = [{"after": "rests", "do": [{"at": 1500, "press": 120, "retry_until": "homing pass 1"}]}]
        seen = self.crashes(f"late-{turn}1", "late", self.install(data, "late", 0))
        self.expect(f"late-{turn}1", f"the first start homes by itself, at {seen['moved']} ms", seen["moved"] is not None and "rests" not in seen["times"])
        self.noted(f"late-{turn}1", seen, settled="new", tried="late", step=REACHED, failed=0, crashed=0)
        if turn == "a":
            self.unpressed(seen["data"])
        # Its page is up for ten seconds before the next crash, so this one was seen; the next one rests again.
        seen = self.crashes(f"late-{turn}2", "late", seen["data"], crashed=True)
        self.expect(f"late-{turn}2", "after the crash it rests and does not move", seen["moved"] is None and "rests" in seen["times"])
        self.noted(f"late-{turn}2", seen, step=REACHED, failed=1, crashed=0)
        seen = self.crashes(f"late-{turn}3", "late", seen["data"], press, crashed=True)
        self.expect(f"late-{turn}3", f"it homes after the press, at {seen['moved']} ms", "rests" in seen["times"] and (seen["moved"] or 0) > seen["times"]["rests"] + 1000)
        self.noted(f"late-{turn}3", seen, failed=2)
        # The third failed start is this one; without a crash's reason it would not count.
        seen = self.goes(f"late-{turn}4", "late", seen["data"], 1)
        self.noted(f"late-{turn}4", seen, crashed=CRASHED | SENT_BACK)
        if turn == "a":  # nobody presses anything here
            seen = self.back(f"late-{turn}5", seen["data"], "late", "the plug is pulled while it rests")
            seen = self.back(f"late-{turn}6", seen["data"], "late", "the page is up for ten seconds")
            for number in (1, 2, 3):
                seen = self.tells(f"late-{turn}{6 + number}", seen["data"], "late", number)
        else:
            seen = self.back(f"late-{turn}5", seen["data"], "late", "nobody reads it")
            seen = self.tells(f"late-{turn}6", seen["data"], "late", 2, click=True)
        name = "late-a10" if turn == "a" else "late-b7"
        seen = self.runs(name, "new", seen["data"])
        self.expect(name, f"it says nothing more and homes by itself, at {seen['moved']} ms",
                    seen["moved"] is not None and not {"rests", "says what was undone"} & set(seen["times"]))
        return seen

    def unpressed(self, data):
        """Nobody presses after the first crash of `late`: the plug within the ten seconds, and once its page was up for longer."""
        for way, wait in (("soon", 4000), ("long", 10500)):      # `late` crashes by itself 14 s after it was switched on
            seen = self.runs(f"plug-{way}1", "late", data, [{"after": "rests", "do": [{"at": wait, "end": True}]}], crashed=True)
            self.expect(f"plug-{way}1", "it rests and does not move", seen["moved"] is None and "rests" in seen["times"])
            self.noted(f"plug-{way}1", seen, tried="late", step=REACHED, failed=1, crashed=int(way == "soon"))
            before = seen["data"]
            if way == "soon":
                seen = self.runs(f"plug-{way}2", "late", seen["data"], [{"after": "rests", "do": [{"at": 1500, "end": True}]}])
                self.expect(f"plug-{way}2", "switched on, it rests again", seen["moved"] is None and "rests" in seen["times"])
            else:
                seen = self.crashes(f"plug-{way}2", "late", seen["data"])
                self.expect(f"plug-{way}2", f"switched on, it homes by itself, at {seen['moved']} ms", seen["moved"] is not None and "rests" not in seen["times"])
            self.noted(f"plug-{way}2", seen, step=REACHED, failed=1)
            if way == "long":       # its page was up for longer than ten seconds, and a remote asks for a restart
                seen = self.runs("asked", "late", before, [{"after": "rests", "do": [{"at": 4000, "end": True}]}], asked=True)
                self.expect("asked", "after a restart by software it rests again and does not move", seen["moved"] is None and "rests" in seen["times"])
                self.noted("asked", seen, tried="late", step=REACHED, failed=1, crashed=1)

    def only_unpressed(self, data):
        """The same way there as in stays() and late(), and nothing else."""
        seen = self.runs("new-1", "new", self.install(data, "new", 1), self.LONG, limit=150000)
        self.noted("new-1", seen, settled="new", tried=None, step=0, failed=0)
        seen = self.crashes("late-a1", "late", self.install(seen["data"], "late", 0))
        self.noted("late-a1", seen, settled="new", tried="late", step=REACHED, failed=0, crashed=0)
        self.unpressed(seen["data"])

    def tells(self, name, data, tried, number, click=False):
        """`new` is back for `tried` and the crash was seen: it homes by itself and says what was undone, for the `number`th time."""
        steps = [{"after": "says what was undone", "do": [{"at": 1500, "press": 120, "retry_until": "menu"}]}] + self.MENU if click else \
            [{"after": "says what was undone", "do": [{"at": 1500, "end": True}]}]
        seen = self.runs(name, "new", data, steps)
        self.expect(name, f"it homes by itself, at {seen['moved']} ms, and then says what was undone",
                    seen["moved"] is not None and "rests" not in seen["times"] and seen["times"].get("says what was undone", 0) > seen["moved"])
        if click or number == 3:
            self.noted(name, seen, settled="new", tried=None, step=0, crashed=0, shown=0)
        else:
            self.noted(name, seen, settled="new", tried=tried, step=BACK, crashed=0, shown=number)
        return seen

    def back(self, name, data, tried, until="", **more):
        """`new` is back for `tried`, which crashed: it rests, homes after a press on the OSSM, and then says what was undone."""
        press = [{"after": "rests", "do": [{"at": 1500, "press": 120, "retry_until": "homing pass 1"}]}]
        steps = {"the plug is pulled while it rests": [{"after": "rests", "do": [{"at": 4000, "end": True}]}],
                 "the page is up for ten seconds": [{"after": "rests", "do": [{"at": 12000, "end": True}]}],
                 "nobody reads it": press + [{"after": "says what was undone", "do": [{"at": 1500, "end": True}]}],
                 "": press + [{"after": "says what was undone", "do": [{"at": 1500, "press": 120, "retry_until": "menu"}]}] + self.MENU}[until]
        seen = self.runs(name, "new", data, steps, **more)
        times, moved = seen["times"], seen["moved"]
        if "rests" not in times:
            self.expect(name, f"it rests, but it moved at {moved} ms", False)
        elif until.startswith("the p"):
            self.expect(name, "it rests and does not move", moved is None and "says what was undone" not in times)
        else:
            self.expect(name, f"it rests, homes after the press, at {moved} ms, and then says what was undone",
                        (moved or 0) > times["rests"] + 1000 and times.get("says what was undone", 0) > moved)
        if until:
            pressed = until.startswith("nobody")
            self.noted(name, seen, settled="new", tried=tried, step=BACK, crashed=CRASHED | SENT_BACK if until.startswith("the plug") else 0, shown=int(pressed))
        else:
            self.noted(name, seen, settled="new", tried=None, step=0, crashed=0)
        return seen

    def early_after(self, data):
        """The same crash as in early(), with a version to come back to that knows the trial."""
        seen = self.crashes("after-1", "early", self.install(data, "early", 0))
        if seen["marks"][0] != TRIED:
            seen = self.crashes("after-2", "early", seen["data"], crashed=True)
            seen = self.crashes("after-3", "early", seen["data"], crashed=True)
            seen = self.goes("after-4", "early", seen["data"], 1)
            return self.back("after-5", seen["data"], "early")
        # The boot loader brings it back, so the crash is this start's own reason.
        return self.back("after-5", seen["data"], "early", crashed=True)

    def cuts(self, data):
        """The plug, pulled after each start."""
        data = self.install(data, "new", 1)
        for turn in range(1, 6):
            seen = self.runs(f"cut-{turn}", "new", data, [{"after": "homing pass 1", "do": [{"at": 1200, "end": True}]}])
            self.noted(f"cut-{turn}", seen, tried="new", step=REACHED, failed=0, crashed=0)
            data = seen["data"]

    def mode(self, data):
        """The version on the board is updated to one that crashes in a mode, three times. After each crash the rod stays where it is, and
        the version before comes back when somebody switches the OSSM on."""
        press = [{"after": "rests", "do": [{"at": 1500, "press": 120, "retry_until": "homing pass 1"}]}]
        plays = [{"after": "menu", "do": [{"at": 1500, "press": 120, "retry_until": "simple penetration"}]},
                 {"after": "simple penetration", "do": [{"at": 1000, "encoder_ramp": {"steps": 30, "each": 4, "every_ms": 50}},
                                                        {"at": 2700, "knob_ramp": {"to": 50, "ms": 800}}]}]
        seen = {"data": self.install(data, "mode", 1)}
        for turn in (1, 2, 3):
            name = f"mode-{turn}"
            seen = self.crashes(name, "mode", seen["data"], (press if turn > 1 else []) + plays, crashed=turn > 1, limit=90000)
            times, moved, last = seen["times"], seen["moved"], seen["last"]
            if turn == 1:
                self.expect(name, f"its first start homes by itself, at {moved} ms", moved is not None and "rests" not in times)
            else:
                self.expect(name, f"after the crash it rests and moves only after the press, at {moved} ms", "rests" in times and (moved or 0) > times["rests"] + 1000)
            self.expect(name, f"it crashes while the rod plays, last seen moving at {last} ms", (last or 0) > times.get("simple penetration", 1 << 30) + 4000)
            self.noted(name, seen, settled=None, tried="mode", step=REACHED, failed=turn - 1, crashed=0)
        third = seen["data"]
        for way, wait in (("soon", 4000), ("long", 12000)):
            name = f"mode-{way}"
            seen = self.runs(f"{name}1", "mode", third, [{"after": "rests", "do": [{"at": wait, "end": True}]}], crashed=True)
            self.expect(f"{name}1", "after the third crash it stays, rests and does not move", seen["moved"] is None and "rests" in seen["times"])
            self.noted(f"{name}1", seen, settled=None, tried="mode", step=REACHED, failed=3, crashed=int(way == "soon"))
            if way == "soon":
                seen = self.runs(f"{name}2", "mode", seen["data"], [{"after": "rests", "do": [{"at": 4000, "end": True}]}])
                self.expect(f"{name}2", "the plug slipped: it rests once more", seen["moved"] is None and "rests" in seen["times"])
                self.noted(f"{name}2", seen, step=REACHED, failed=4, crashed=1)
            else:
                again = self.runs(f"{name}2", "mode", seen["data"], [{"after": "rests", "do": [{"at": 4000, "end": True}]}], asked=True)
                self.expect(f"{name}2", "after a restart by software it stays and rests again", again["moved"] is None and "rests" in again["times"])
                self.noted(f"{name}2", again, step=REACHED, failed=3, crashed=1)
            seen = self.goes(f"{name}3", "mode", seen["data"], 0, crashed=False, failed=4 if way == "soon" else 3)
            self.noted(f"{name}3", seen, settled=None, crashed=0)
            for turn in ("4", "5") if way == "long" else ("4",):
                seen = self.runs(f"{name}{turn}", "old", seen["data"])
                self.expect(f"{name}{turn}", f"the version before is back and stays: {seen['marks']}", self.next(seen["data"]) == 0)
        self.expect(f"{name}{turn}", "the stored drawing is still there", stored(seen["data"]).get(("drawnPattern", "slot4_0")) == storage.drawing())

    def early(self, data):
        """It never gets to its first point. The old version is the one to come back to, but not right after a crash."""
        before = stored(data)
        seen = self.crashes("early-1", "early", self.install(data, "early", 1))
        self.noted("early-1", seen, tried="early", step=STARTED, failed=0)
        self.expect("early-1", "no first point, no move", "first point" not in seen["times"] and seen["moved"] is None)
        if seen["marks"][1] != TRIED:
            seen = self.crashes("early-2", "early", seen["data"], crashed=True)
            self.noted("early-2", seen, step=STARTED, failed=1)
            seen = self.crashes("early-3", "early", seen["data"], crashed=True)
            self.noted("early-3", seen, step=STARTED, failed=2)
            seen = self.crashes("early-4", "early", seen["data"], crashed=True)
            self.noted("early-4", seen, step=STARTED, failed=3, crashed=1)
            seen = self.crashes("early-5", "early", seen["data"], crashed=True)
            self.noted("early-5", seen, step=STARTED, failed=4, crashed=1)
            # A crash there has no page to wait for: the first time it is switched on is enough.
            seen = self.goes("early-6", "early", seen["data"], 0, crashed=False, failed=4)
        for turn in ("7", "8"):
            seen = self.runs(f"early-{turn}", "old", seen["data"])
        self.expect("early-8", f"the old version stays: {seen['marks']}", self.next(seen["data"]) == 0)
        after = stored(seen["data"])
        changed = sorted(name for name in before if after.get(name) != before[name])
        say("   settings of the old version:", len(before), "changed since:", changed, "new:", sorted(name for name in after if name not in before))
        self.expect("early-8", "the stored drawing is still there", after.get(("drawnPattern", "slot4_0")) == storage.drawing())

    def guard(self, work, *args):
        try:
            work(*args)
        except Exception as error:  # noqa: BLE001 - one part must not take the others with it
            traceback.print_exc()
            self.problems.append(f"{work.__name__}: {type(error).__name__}: {error}")

    def time(self):
        """The same start of the branch before, from the same flash."""
        data = bytearray(self.flash)
        data[self.at[0]:self.at[0] + len(self.image["base"])] = self.image["base"]
        seen = self.runs("base-1", "base", bytes(data), self.LONG, limit=150000)
        seen = self.runs("base-2", "base", seen["data"])
        self.took("the branch before", seen)

    def all(self):
        seen = self.runs("old", "old", self.flash)
        only = os.environ.get("ONLY")
        if only:
            self.guard({"unpressed": self.only_unpressed, "mode": self.mode, "early": self.early}[only], seen["data"])
            say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
            return bool(self.problems)
        parts = [threading.Thread(target=self.guard, args=args) for args in ((self.stays, seen["data"]), (self.cuts, seen["data"]), (self.early, seen["data"]), (self.time,))]
        [t.start() for t in parts], [t.join() for t in parts]
        say("ALL OK" if not self.problems else "PROBLEMS:\n  " + "\n  ".join(self.problems))
        return bool(self.problems)


if __name__ == "__main__":
    Path(sys.argv[4]).mkdir(parents=True, exist_ok=True)
    sys.exit(Starts(*sys.argv[1:5], dict(pair.split("=") for pair in sys.argv[5:])).all())
