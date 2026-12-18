#!/usr/bin/env python3
"""Plot an OSSM Ramp Test serial log (software/firmware/docs/ramp-test.md).

Usage: plot_ramp_test.py LOG [--no-steps]

Writes next to the log:
  <log>-summary.csv     one row per step (the RAMP_TEST lines)
  <log>-overview.png    max/RMS lag and end errors against register 0x03
  <log>-step-NN.png     commanded and measured position and lag against time
"""
import argparse
import csv
import os
import sys
from collections import defaultdict

SUMMARY_COLUMNS = [
    "step", "reg03", "ramp_mm_s2", "ff_pct", "pattern", "speed_pct", "samples",
    "max_lag_mm", "rms_lag_mm", "deep_end_err_mm", "shallow_end_err_mm",
    "cmd_min_mm", "cmd_max_mm", "meas_min_mm", "meas_max_mm", "peak_amps", "result",
]


def parse(path):
    steps, traces, header = [], defaultdict(list), {}
    with open(path, errors="replace") as handle:
        for raw in handle:
            # Lines can carry a monitor's timestamp or colour prefix.
            for tag in ("RAMP_TEST,", "RAMP_TRACE,"):
                at = raw.find(tag)
                if at >= 0:
                    line = raw[at:].strip()
                    break
            else:
                continue
            fields = line.split(",")
            if fields[0] == "RAMP_TEST":
                if fields[1] == "begin":
                    header = dict(f.split("=", 1) for f in fields[2:] if "=" in f)
                elif fields[1].isdigit() and len(fields) >= len(SUMMARY_COLUMNS) + 1:
                    steps.append(dict(zip(SUMMARY_COLUMNS, fields[1:len(SUMMARY_COLUMNS) + 1])))
            elif fields[0] == "RAMP_TRACE" and fields[1].isdigit() and len(fields) >= 7:
                try:
                    traces[int(fields[1])].append(tuple(float(x) for x in fields[2:7]))
                except ValueError:
                    pass
    return header, steps, traces


def num(text):
    try:
        return float(text)
    except (TypeError, ValueError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("log")
    parser.add_argument("--no-steps", action="store_true", help="skip the per-step plots")
    args = parser.parse_args()

    header, steps, traces = parse(args.log)
    if not steps:
        sys.exit("No RAMP_TEST step lines in the log")
    base = os.path.splitext(args.log)[0]

    with open(base + "-summary.csv", "w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=SUMMARY_COLUMNS)
        writer.writeheader()
        writer.writerows(steps)
    print(f"{len(steps)} steps -> {base}-summary.csv")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed: wrote the CSV only (pip install matplotlib)")
        return

    ran = [s for s in steps if s["result"] == "ok"]
    groups = defaultdict(list)
    for s in ran:
        groups[(s["pattern"], s["speed_pct"])].append(s)
    fig, axes = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    for (pattern, speed), rows in sorted(groups.items()):
        rows.sort(key=lambda r: int(r["reg03"]))
        x = [int(r["reg03"]) for r in rows]
        label = f"{pattern} {speed}%"
        line, = axes[0].plot(x, [num(r["max_lag_mm"]) for r in rows], "o-", label=label)
        axes[0].plot(x, [num(r["rms_lag_mm"]) for r in rows], "x--", color=line.get_color())
        axes[1].plot(x, [num(r["deep_end_err_mm"]) for r in rows], "o-", color=line.get_color())
        axes[1].plot(x, [num(r["shallow_end_err_mm"]) for r in rows], "s:", color=line.get_color())
    axes[0].set_ylabel("lag mm (o max, x RMS)")
    axes[1].set_ylabel("end error mm (o deep, s shallow)\n+ overshoot, - short")
    axes[1].axhline(0, color="grey", linewidth=0.5)
    axes[1].set_xlabel("register 0x03 (<60000 ramp (r/min)/s, 600xx = no ramp, feed-forward xx %)")
    axes[0].legend(fontsize=7, ncol=2)
    title = f"Ramp Test {header.get('program', '')}: drive's own 0x03 = {header.get('original', '?')}"
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(base + "-overview.png", dpi=120)
    plt.close(fig)
    print(f"-> {base}-overview.png")

    if args.no_steps:
        return
    for s in ran:
        number = int(s["step"])
        rows = traces.get(number)
        if not rows:
            continue
        t = [r[0] / 1000.0 for r in rows]
        fig, (top, bottom) = plt.subplots(2, 1, figsize=(11, 6), sharex=True,
                                          gridspec_kw={"height_ratios": [3, 1]})
        top.plot(t, [r[1] for r in rows], label="commanded (pulses)")
        top.plot(t, [r[2] for r in rows], label="measured (encoder)")
        top.set_ylabel("position mm")
        top.legend(fontsize=8)
        bottom.plot(t, [r[3] for r in rows], color="tab:red")
        bottom.axhline(0, color="grey", linewidth=0.5)
        bottom.set_ylabel("lag mm")
        bottom.set_xlabel("s")
        ramp = f"{s['ramp_mm_s2']} mm/s²" if s["ff_pct"] == "-1" else f"no ramp, FF {s['ff_pct']}%"
        top.set_title(f"step {number}: 0x03={s['reg03']} ({ramp}), {s['pattern']} {s['speed_pct']}%, "
                      f"max lag {s['max_lag_mm']} mm, peak {s['peak_amps']} A")
        fig.tight_layout()
        fig.savefig(f"{base}-step-{number:02d}.png", dpi=100)
        plt.close(fig)
    print(f"-> {len(ran)} step plots")


if __name__ == "__main__":
    main()
