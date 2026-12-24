#!/usr/bin/env python3
"""Find Depth (auto-depth by touch) bench checklist over USB serial.

Runs the scripted parts of software/firmware/docs/auto-depth.md, "Bench
checklist", on a development build with an OSSM HAT that owns the bus in
STEP/DIR control. The machine must be homed and in the menu. Every step is a
USB serial command; the script never writes a drive register itself.

    pip install pyserial
    python3 bench_auto_depth.py --port /dev/cu.usbserial-0001 [--tests 1,2,3,4,5]
        [--pad-mm 120] [--guard] [--log out.log] [--json out.json]

--pad-mm is where the padded stop sits, millimetres out from home, when one
is fitted (tests 3 and 4 need one; test 2 needs the travel clear). Without
it, test 2 runs and tests 3-4 report what they measured without a pad check.
--guard adds test 6, which ends on the error page (reset the board after).
"""
import argparse
import json
import re
import statistics
import sys
import time

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    sys.exit("pip install pyserial")


class Board:
    def __init__(self, port, baud, log):
        self.s = serial.Serial(port, baud, timeout=0.05)
        self.log = open(log, "a") if log else None
        self.lines = []

    def pump(self, seconds=0.0):
        end = time.time() + seconds
        while True:
            raw = self.s.readline()
            if raw:
                line = raw.decode("utf-8", "replace").rstrip()
                self.lines.append((time.time(), line))
                if self.log:
                    self.log.write(f"{time.time():.3f} {line}\n")
            elif time.time() >= end:
                return

    def send(self, command):
        if self.log:
            self.log.write(f"{time.time():.3f} >> {command}\n")
        self.s.write((command + "\n").encode())
        self.s.flush()

    def mark(self):
        return len(self.lines)

    def since(self, i, pattern):
        rx = re.compile(pattern)
        return [l for _, l in self.lines[i:] if rx.search(l)]

    def wait(self, i, pattern, timeout):
        end = time.time() + timeout
        rx = re.compile(pattern)
        while time.time() < end:
            self.pump(0.05)
            for _, l in self.lines[i:]:
                if rx.search(l):
                    return l
        return None

    def status(self):
        i = self.mark()
        self.send("finddepth")
        line = self.wait(i, r"^RAD_FINDDEPTH \{", 2)
        return json.loads(line.split(" ", 1)[1]) if line else None

    def wait_phase(self, phases, timeout):
        end = time.time() + timeout
        while time.time() < end:
            st = self.status()
            if st and st["phase"] in phases:
                return st
            self.pump(0.2)
        return None


def kv(line):
    out = {}
    for part in line.split(",")[2:]:
        if "=" in part:
            k, v = part.split("=", 1)
            try:
                out[k] = float(v)
            except ValueError:
                out[k] = v
    return out


RESULTS = []


def verdict(name, ok, **data):
    RESULTS.append({"test": name, "pass": bool(ok), **data})
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {json.dumps(data)}")


def enter(b):
    i = b.mark()
    b.send("finddepth enter")
    ok = b.wait(i, r"RAD_FINDDEPTH_ENTER (ok|refused)", 3)
    if not ok or "refused" in ok:
        return None
    return b.wait_phase({"ready", "found", "unavailable"}, 15)


def leave(b):
    i = b.mark()
    b.send("finddepth leave")
    b.wait(i, r"RAD_FINDDEPTH_LEAVE", 2)
    end = time.time() + 30
    while time.time() < end:
        st = b.status()
        if st and not st["running"]:
            return True
        b.pump(0.3)
    return False


def touch(b, timeout=60):
    """One touch; returns (found-line-values or None, confirm values, abort line)."""
    i = b.mark()
    b.send("finddepth go")
    line = b.wait(i, r"^FINDDEPTH,(found|abort),", timeout)
    confirm = b.since(i, r"^FINDDEPTH,confirm,")
    contact = b.since(i, r"^FINDDEPTH,contact,")
    b.wait(i, r"^FINDDEPTH,retracted,", 20)
    return line, (kv(confirm[-1]) if confirm else {}), (kv(contact[-1]) if contact else {})


def test1(b, a):
    st = enter(b)
    i = b.mark()
    b.pump(3)
    moved = b.since(i, r"^FINDDEPTH,approach,")
    verdict("1 entry, Warm Up cap, no motion before a press", bool(st) and st["phase"] != "unavailable" and not moved,
            phase=st and st["phase"], cap=st and st["capPercent"], rail=st and st["railMm"])


def test2(b, a):
    """Free travel: no obstacle in the way. Every touch must end noContact."""
    results = {}
    ok = True
    for stiff in (100, 50, 0):
        b.send(f"stiffness {stiff}")
        b.pump(1)
        b.send("finddepth stream 20")
        i = b.mark()
        line, conf, cont = touch(b, 90)
        b.send("finddepth stream 0")
        rows = [l.split(",") for l in b.since(i, r"^FINDDEPTH,\d+,approach,")]
        lags = [float(r[5]) for r in rows if len(r) >= 9]
        forces = [int(r[6]) for r in rows if len(r) >= 9]
        free = bool(line) and "abort" in line and "noContact" in line
        results[stiff] = {"result": line, "maxLagMm": max(lags, default=None), "maxForce": max(forces, default=None),
                          "falseContact": cont or None}
        ok = ok and free
    b.send("stiffness 100")
    verdict("2 no false trigger in free travel (stiffness 100/50/0)", ok, runs=results)


def repeat_at(b, n, timeout):
    i = b.mark()
    b.send(f"finddepth repeat {n}")
    end = time.time() + timeout
    while time.time() < end:
        b.pump(0.2)
        reps = b.since(i, r"^FINDDEPTH,repeat,")
        if reps and kv(reps[-1]).get("left") == 0:
            break
        if b.since(i, r"^FINDDEPTH,abort,"):
            break
    found = [kv(l) for l in b.since(i, r"^FINDDEPTH,found,")]
    confirms = [kv(l) for l in b.since(i, r"^FINDDEPTH,confirm,")]
    contacts = [kv(l) for l in b.since(i, r"^FINDDEPTH,contact,")]
    aborts = b.since(i, r"^FINDDEPTH,abort,")
    return found, confirms, contacts, aborts


def test3(b, a):
    """Repeatability against the padded stop at Stiffness 100, 50, 0."""
    per = {}
    ok = True
    means = []
    for stiff in (100, 50, 0):
        b.send(f"stiffness {stiff}")
        b.pump(1)
        found, confirms, contacts, aborts = repeat_at(b, a.repeat, 60 * a.repeat)
        pts = [f["contact"] for f in found]
        rng = (max(pts) - min(pts)) if len(pts) >= 2 else None
        per[stiff] = {
            "contacts": pts,
            "rangeMm": rng,
            "sdMm": statistics.pstdev(pts) if len(pts) >= 2 else None,
            "causes": [c.get("cause") for c in contacts],
            "disagree": sum(1 for c in confirms if c.get("disagree") == 1),
            "byErrorMinusMeasured": [round(c["byError"] - c["measured"], 2) for c in confirms
                                     if c.get("byError", -1) > 0 and c.get("measured", -1) > 0],
            "aborts": aborts,
        }
        good = len(pts) == a.repeat and rng is not None and rng <= a.range_mm and not aborts
        if a.pad_mm is not None and pts:
            per[stiff]["padErrorMm"] = round(statistics.mean(pts) - a.pad_mm, 2)
            good = good and abs(statistics.mean(pts) - a.pad_mm) <= a.pad_tol
        if pts:
            means.append(statistics.mean(pts))
        ok = ok and good
    b.send("stiffness 100")
    shift = (max(means) - min(means)) if len(means) >= 2 else None
    ok = ok and shift is not None and shift <= a.shift_mm
    verdict("3 repeatability against the pad across stiffness", ok, perStiffness=per, meanShiftMm=shift)


def test4(b, a):
    """Margin: Depth = contact - margin, and the Stroke Engine / Streaming Depth it gives."""
    line, _, _ = touch(b)
    if not line or "found" not in line:
        verdict("4 margin setting", False, touch=line)
        return
    rows = {}
    ok = True
    for margin in (0, 10, 25):
        b.send(f"finddepth margin {margin}")
        b.pump(0.5)
        st = b.status()
        want = max(0.0, st["foundContactMm"] - margin)
        rail = st["railMm"]
        se_mm = 6 + st["strokeEngineDepth"] / 100 * rail
        st_mm = st["streamingDepth"] / 100 * rail
        good = abs(st["depthMm"] - want) < 0.05 and se_mm <= want + 0.01 and want - se_mm < rail / 100 + 0.01 \
            and st_mm <= want + 0.01 and want - st_mm < rail / 100 + 0.01
        rows[margin] = {"depthMm": st["depthMm"], "seDepth": st["strokeEngineDepth"], "seMm": round(se_mm, 2),
                        "streamDepth": st["streamingDepth"], "streamMm": round(st_mm, 2)}
        ok = ok and good
    b.send("finddepth margin 10")
    verdict("4 margin setting and the Depth it gives", ok, rail=rail, contact=st["foundContactMm"], margins=rows,
            next="enter Stroke Engine: settings.depth must equal seDepth at margin 10")


def test5(b, a):
    """Leaving during an approach retracts and drops the cap; telemetry loss is not needed."""
    i = b.mark()
    b.send("finddepth go")
    b.wait(i, r"^FINDDEPTH,approach,", 5)
    b.pump(1.0)
    b.send("finddepth leave")
    retracted = b.wait(i, r"^FINDDEPTH,retracted,", 20)
    left = leave(b)
    verdict("5 leave mid-approach: retract, menu", bool(retracted) and left, retracted=retracted)
    enter(b)


def test6(b, a):
    """A drive guard stop during an approach retracts first (ends on the error page)."""
    i = b.mark()
    b.send("finddepth go")
    b.wait(i, r"^FINDDEPTH,approach,", 5)
    b.pump(1.0)
    b.send("guard sim alarm 21")  # 0x15 over-voltage: a halting alarm
    ab = b.wait(i, r"^FINDDEPTH,abort,reason=guard", 10)
    rt = b.wait(i, r"^FINDDEPTH,retracted,", 20)
    b.send("guard sim off")
    verdict("6 guard stop mid-approach retracts", bool(ab) and bool(rt), abort=ab, retracted=rt,
            note="board is on the error page: reset it")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", required=True)
    p.add_argument("--baud", type=int, default=115200)
    p.add_argument("--tests", default="1,2,3,4,5")
    p.add_argument("--pad-mm", type=float, default=None)
    p.add_argument("--pad-tol", type=float, default=5.0)
    p.add_argument("--repeat", type=int, default=5)
    p.add_argument("--range-mm", type=float, default=2.0)
    p.add_argument("--shift-mm", type=float, default=3.0)
    p.add_argument("--guard", action="store_true")
    p.add_argument("--log")
    p.add_argument("--json")
    a = p.parse_args()
    b = Board(a.port, a.baud, a.log)
    b.pump(1)
    tests = {"1": test1, "2": test2, "3": test3, "4": test4, "5": test5}
    wanted = [t.strip() for t in a.tests.split(",") if t.strip()]
    if not enter(b):
        sys.exit("Find Depth refused: home the machine and leave it in the menu (development build, OSSM HAT).")
    for t in wanted:
        if t == "2" and a.pad_mm is not None:
            print("note: test 2 needs the travel clear; skipped with --pad-mm")
            continue
        tests[t](b, a)
    if a.guard:
        test6(b, a)
    else:
        leave(b)
    if a.json:
        json.dump(RESULTS, open(a.json, "w"), indent=2)
    print(f"\n{sum(r['pass'] for r in RESULTS)}/{len(RESULTS)} passed")


if __name__ == "__main__":
    main()
