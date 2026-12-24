#!/usr/bin/env python3
"""Warm Up Mode lead limit: bench check over USB serial.

Runs software/firmware/docs/warm-up-lead-limit.md, "Bench check", on a
development build with an OSSM HAT that owns the bus in STEP/DIR control.
The machine must be homed and in the menu, with nothing on the carriage.
Every step is a USB serial command; the obstacle is simulated by the
firmware lowering the servo's output cap (`lead sim`), so the script never
writes a drive register itself.

    pip install pyserial
    python3 bench_lead_limit.py --port /dev/cu.usbserial-0001
        [--speed 15] [--cap 9] [--hold-ms 800] [--strokes 6]
        [--log out.log] [--csv out.csv] [--json out.json]

Three runs of Warm Up Mode at --speed:
  free   no obstacle, at least five turn-rounds (the stroke and its period
         are measured here, so slow speeds work): the limit must never engage.
  on     an obstacle (cap --cap % from 60 % of the stroke, for --hold-ms,
         then gone) with the lead limit on.
  off    the same obstacle with the lead limit off (`lead off`).
Pass: free never governs; "on" keeps the lead within the limit (plus the
contact transient) and its catch-up after the obstacle goes is gentler than
"off"'s. The numbers are printed and written to --json.
"""
import argparse
import json
import re
import sys
import time

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    sys.exit("pip install pyserial")

COLUMNS = ["ms", "sequence", "governing", "leadMm", "allowedMm", "limitMmS", "commandedMmS",
           "wantedMmS", "carriageMmS", "measuredMm", "simCapPercent", "freeLeadMm"]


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

    def wait(self, i, pattern, timeout):
        end = time.time() + timeout
        rx = re.compile(pattern)
        while time.time() < end:
            self.pump(0.05)
            for _, l in self.lines[i:]:
                if rx.search(l):
                    return l
        return None

    def ask(self, command, pattern, timeout=2):
        i = self.mark()
        self.send(command)
        return self.wait(i, pattern, timeout)

    def status(self):
        line = self.ask("lead", r"^RAD_LEAD \{")
        return json.loads(line.split(" ", 1)[1]) if line else None

    def rows(self, i):
        out = []
        for _, l in self.lines[i:]:
            if l.startswith("LEAD,"):
                parts = l.split(",")[1:]
                if len(parts) != len(COLUMNS):
                    continue
                try:
                    out.append(dict(zip(COLUMNS, (float(p) for p in parts))))
                except ValueError:
                    pass
        return out


def reversals(rows):
    """Times (ms) where the command turned round."""
    out, last = [], 0
    for r in rows:
        v = r["commandedMmS"]
        sign = 1 if v > 1 else -1 if v < -1 else 0
        if sign and last and sign != last:
            out.append(r["ms"])
        if sign:
            last = sign
    return out


def run_free(board, min_turns=5, longest=60):
    """Free running until the command has turned round `min_turns` times, so
    the stroke and its period are known at any speed."""
    i = board.mark()
    end = time.time() + longest
    while time.time() < end:
        board.pump(1)
        if len(reversals(board.rows(i))) >= min_turns:
            break
    rows = board.rows(i)
    print(f"  free: {len(rows)} readings, {len(reversals(rows))} turn-rounds")
    return rows


def run(board, name, seconds):
    i = board.mark()
    board.pump(seconds)
    rows = board.rows(i)
    print(f"  {name}: {len(rows)} readings")
    return rows


def summarize(rows, sim_rows_only=False):
    if sim_rows_only:
        # From the first simulated reading to 1.5 s after the last.
        sim = [r for r in rows if r["simCapPercent"] > 0]
        if not sim:
            return {"obstacle": False}
        start, end = sim[0]["ms"], sim[-1]["ms"]
        during = [r for r in rows if start <= r["ms"] <= end]
        after = [r for r in rows if end < r["ms"] <= end + 1500]
        return {
            "obstacle": True,
            "obstacleMs": end - start,
            "peakLeadMm": max(r["leadMm"] for r in during),
            "leadAtReleaseMm": during[-1]["leadMm"],
            "allowedAtReleaseMm": during[-1]["allowedMm"],
            "governedShare": sum(r["governing"] for r in during) / len(during),
            "peakCatchUpMmS": max((r["carriageMmS"] for r in after), default=None),
            "peakCatchUpLeadMm": max((r["leadMm"] for r in after), default=None),
        }
    return {
        "peakLeadMm": max((r["leadMm"] for r in rows), default=None),
        "governedReadings": int(sum(r["governing"] for r in rows)),
        "peakCarriageMmS": max((abs(r["carriageMmS"]) for r in rows), default=None),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--speed", type=float, default=15)
    ap.add_argument("--cap", type=float, default=9)
    ap.add_argument("--hold-ms", type=int, default=800)
    ap.add_argument("--depth", type=float, default=80, help="Depth %% set once playing (lead window)")
    ap.add_argument("--stroke", type=float, default=65, help="Stroke %% set once playing (lead window)")
    ap.add_argument("--strokes", type=int, default=6, help="obstacle runs last about this many strokes")
    ap.add_argument("--log")
    ap.add_argument("--csv")
    ap.add_argument("--json")
    a = ap.parse_args()

    b = Board(a.port, a.baud, a.log)
    b.pump(0.5)
    if not b.status():
        sys.exit("no RAD_LEAD answer: is this a development build of the lead-limit branch?")
    b.ask("lead on", r"^RAD_LEAD ")
    b.ask("lead sim off", r"^RAD_LEAD ")
    b.ask("lead reset", r"^RAD_LEAD_RESET")
    b.ask("lead stream 50", r"^LEAD_STREAM")
    if not b.ask(f"lead play {a.speed}", r"^RAD_LEAD_PLAY ok", 5):
        b.send("lead stream 0")
        sys.exit("Warm Up Mode did not start: home the machine and leave it in the menu")
    # Stroke Engine's entry resets Depth and Stroke, so the window comes after.
    b.pump(0.5)
    if not b.ask(f"lead window {a.depth} {a.stroke}", r"^RAD_LEAD_WINDOW", 2):
        b.send("lead stop")
        b.send("lead stream 0")
        sys.exit("no RAD_LEAD_WINDOW answer: flash a build with `lead window`")
    results = {"speed": a.speed, "depth": a.depth, "stroke": a.stroke, "cap": a.cap, "holdMs": a.hold_ms}
    all_rows = {}
    try:
        b.pump(4)  # settle into the pattern and past the learning grace (2.5 s)
        print("free run")
        free = run_free(b)
        all_rows["free"] = free
        results["free"] = summarize(free)
        turns = reversals(free)
        if len(turns) < 3:
            raise SystemExit("the pattern did not turn round 3 times in 60 s: speed too low, or held?")
        # Whole strokes only, from the first turn-round to the last.
        span = [r for r in free if turns[0] <= r["ms"] <= turns[-1]]
        positions = [r["measuredMm"] for r in span]
        low, high = min(positions), max(positions)
        if high - low < 10:
            raise SystemExit(f"stroke only {high - low:.1f} mm: set a longer stroke before the run")
        from_mm = low + 0.6 * (high - low)
        period_s = 2 * (turns[-1] - turns[0]) / (len(turns) - 1) / 1000.0
        results["strokeMm"] = [low, high]
        results["strokePeriodS"] = period_s
        results["obstacleFromMm"] = from_mm
        results["freeLeadMm"] = free[-1]["freeLeadMm"]
        seconds = max(6.0, a.strokes * period_s)
        for name, on in (("on", True), ("off", False)):
            b.ask("lead on" if on else "lead off", r"^RAD_LEAD ")
            b.ask(f"lead sim {a.cap} {from_mm:.1f} {a.hold_ms}", r"^RAD_LEAD ")
            print(f"obstacle, lead limit {name}")
            rows = run(b, name, seconds)
            b.ask("lead sim off", r"^RAD_LEAD ")
            b.pump(2)
            all_rows[name] = rows
            results[name] = summarize(rows, sim_rows_only=True)
    finally:
        b.send("lead sim off")
        b.send("lead on")
        b.send("lead stop")
        b.send("lead stream 0")
        b.pump(1)

    status = b.status()
    results["tuning"] = status.get("tuning") if status else None
    free_ok = results["free"]["governedReadings"] == 0
    on, off = results.get("on", {}), results.get("off", {})
    checks = {
        "free_never_governed": free_ok,
        "obstacle_seen": bool(on.get("obstacle")) and bool(off.get("obstacle")),
        "on_lead_at_release_within_limit": on.get("leadAtReleaseMm") is not None
        and on["leadAtReleaseMm"] <= on["allowedAtReleaseMm"] + 1.0,
        "on_catch_up_gentler_than_off": on.get("peakCatchUpMmS") is not None and off.get("peakCatchUpMmS") is not None
        and on["peakCatchUpMmS"] < off["peakCatchUpMmS"],
    }
    results["checks"] = checks
    results["pass"] = all(checks.values())
    print(json.dumps(results, indent=2))
    if a.json:
        with open(a.json, "w") as f:
            json.dump(results, f, indent=2)
    if a.csv:
        with open(a.csv, "w") as f:
            f.write("run," + ",".join(COLUMNS) + "\n")
            for name, rows in all_rows.items():
                for r in rows:
                    f.write(name + "," + ",".join(f"{r[c]:g}" for c in COLUMNS) + "\n")
    sys.exit(0 if results["pass"] else 1)


if __name__ == "__main__":
    main()
