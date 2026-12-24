"""Run files (`rad-run/1`, product `ossm`), the run index (`rad-run-index/1`),
their summary, the checks every run file must pass, and comparisons between
runs. `rad-run/1` is the format the DTT, RADR and LKBX emulators write too;
files written as `ossm-run/1` (`*.ossmrun.json`) before the move are still read.
"""
import datetime
import gzip
import hashlib
import json
import os
import re

RUN_SCHEMA = "rad-run/1"
INDEX_SCHEMA = "rad-run-index/1"
OLD_RUN_SCHEMA = "ossm-run/1"                       # read, never written
PRODUCT = "ossm"
RUN_SUFFIX = ".radrun.json"
RUN_SUFFIXES = (".radrun.json", ".radrun.json.gz", ".ossmrun.json", ".ossmrun.json.gz")
SCREEN_W, SCREEN_H = 128, 64
V0_KEYS = ("motion", "frames", "uniq", "settings", "events", "log", "health", "enc", "button", "tasks",
           "grid", "heap", "heap_total", "failures", "chapters", "start", "end", "meta")
V1_KEYS = ("schema", "source", "scenario", "emulator", "mode", "created", "summary")
RAD_KEYS = ("product", "variant", "screen", "inputs")
SUMMARY_KEYS = ("duration_ms", "ram_free_min", "ram_largest_min", "ram_min_since_boot", "failed_allocs",
                "restarts", "endstop_contacts", "homing", "stack_peaks", "verdict", "notes")
RAD_SUMMARY_KEYS = ("panics", "milestones")
SECRET_FLAGS = ("MQTT_USERNAME", "MQTT_PASSWORD")
WARN_BYTES, MAX_BYTES = 1 << 20, 8 << 20
# Content a run file must never carry, whatever the firmware printed.
FORBIDDEN = {
    "private key": re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY"),
    "url with credentials": re.compile(r"[a-z][a-z0-9+.-]*://[^/\s:@\"]+:[^/\s:@\"]+@"),
    "ELF image": re.compile(r"\"f0VMR[A-Za-z0-9+/]{64,}|\\u007fELF"),
}


def now_iso():
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def read_run(path):
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", encoding="utf-8") as f:
        return json.load(f)


def is_run_file(name):
    return name.endswith(RUN_SUFFIXES)


def run_stem(name):
    """`stroke-engine.radrun.json.gz` -> `stroke-engine` (also for the older `.ossmrun` names)."""
    for suffix in sorted(RUN_SUFFIXES, key=len, reverse=True):
        if name.endswith(suffix):
            return name[:-len(suffix)]
    return name


def variant_of(source):
    """`v2` (16 MB) unless the PlatformIO environment is a 4 MB one."""
    return "v1" if "4mb" in str((source or {}).get("env", "")).lower() else "v2"


def write_run(run, path):
    text = json.dumps(run, separators=(",", ":"), ensure_ascii=False)
    if path.endswith(".gz"):
        with gzip.GzipFile(path, "wb", mtime=0) as f:
            f.write(text.encode("utf-8"))
    else:
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
    return len(text.encode("utf-8"))


# ------------------------------------------------------------------ secrets ----
def secret_needles(firmware_dir):
    """{flag name: set of values} of the credentials platformio.ini builds in.
    The values are only ever compared and counted, never shown."""
    needles = {}
    path = os.path.join(firmware_dir or "", "platformio.ini")
    if not firmware_dir or not os.path.exists(path):
        return needles
    with open(path, encoding="utf-8", errors="replace") as f:
        for flag, value in re.findall(r"-D\s*(%s)\s*=\s*(\S+)" % "|".join(SECRET_FLAGS), f.read()):
            value = re.sub(r"^[\\'\"]+|[\\'\"]+$", "", value)
            if len(value) >= 4:
                needles.setdefault(flag, set()).add(value)
    return needles


def count_secrets(text, needles):
    return {flag: sum(text.count(v) for v in values) for flag, values in needles.items()}


def scrub(obj, needles):
    """Replace every credential value in every string. -> (object, replacements)."""
    values = sorted({v for vs in needles.values() for v in vs}, key=len, reverse=True)
    count = 0

    def walk(x):
        nonlocal count
        if isinstance(x, str):
            for v in values:
                if v in x:
                    count += x.count(v)
                    x = x.replace(v, "[redacted]")
            return x
        if isinstance(x, list):
            return [walk(i) for i in x]
        if isinstance(x, dict):
            return {k: walk(v) for k, v in x.items()}
        return x

    return (walk(obj), count) if values else (obj, 0)


# ------------------------------------------------------------------ summary ----
def summarize(d, facts, result, scenario=None, mode="recorded"):
    """The numbers a reviewer compares between two builds, and a verdict.

    pass        the scenario reached its end and nothing below was seen
    fail        a finding: panic or restart that the scenario did not ask for,
                failed homing, failed allocation, a rod that moved while it had
                to rest, or an `expect` of the scenario not met
    incomplete  the scenario did not reach its end (a click was not taken, a
                limit was reached, the emulator stopped) and there is no finding
    """
    events = d["events"]
    msgs = [e["msg"] for e in events]
    notes = []
    recorded = facts.get("tasks_recorded")
    s = {"duration_ms": d["end"]}
    # Lowest free RAM: the heaps' own low-water mark when the run has it, and every figure
    # that was sampled. The 4 Hz samples alone miss the short dip while the firmware starts.
    known = [r[1] for r in d.get("ram", [])] + [r[1] for r in d["heap"]] + [h[3] for h in d["health"]]
    if facts.get("ram_low") is not None:
        known.append(facts["ram_low"])
    s["ram_free_min"] = min(known, default=None)
    homed = next((e["t"] for i, e in enumerate(events) if e["msg"] == "menu"
                  and "homing pass 2" in msgs[:i]), None)
    s["ram_free_min_after_homing"] = None if homed is None else min(
        (r[1] for r in d.get("ram", []) if r[0] >= homed), default=None)
    if d["heap"]:
        s["ram_largest_min"] = min(r[2] for r in d["heap"])
    elif d["health"]:
        s["ram_largest_min"] = min(h[2] for h in d["health"])
        notes.append("largest block from the firmware's RAD_HEALTH lines (every 5 s), not from a heap walk")
    else:
        s["ram_largest_min"] = None
    s["ram_min_since_boot"] = d["health"][-1][3] if d["health"] else None
    s["failed_allocs"] = len(d["failures"]) if recorded else None
    s["restarts"] = max(facts.get("boots", 1) - 1, result.get("restarts", 0), 0)
    s["panics"] = 1 if result.get("panic") else 0
    labels = milestone_labels(scenario)
    s["milestones"] = list(dict.fromkeys(m for m in msgs if m in labels))
    s["endstop_contacts"] = msgs.count("carriage reached a hard stop")
    if "homing failed" in msgs:
        s["homing"] = "failed"
    elif "homing pass 2" in msgs and "menu" in msgs[msgs.index("homing pass 2"):]:
        s["homing"] = "ok"
    elif "homing pass 1" in msgs:
        s["homing"] = "unfinished"
    else:
        s["homing"] = "none"
    peaks = {}
    for t in d["tasks"]:
        if t.get("hwm") is not None and t.get("stack"):
            if t["name"] not in peaks or t["hwm"] > peaks[t["name"]][0]:
                peaks[t["name"]] = [t["hwm"], t["stack"]]
    s["stack_peaks"] = peaks if recorded else None

    findings = []
    if result.get("panic"):
        frames = " <- ".join(result.get("panic_bt", [])[:4])
        findings.append(f"firmware panic{': ' + frames if frames else ''}")
    # The scenario's own `crash` and `unplug` actions restart it too.
    unasked = s["restarts"] - result.get("crashes", 0) - result.get("power_cuts", 0)
    if unasked > 0:
        findings.append(f"the firmware restarted {unasked} time(s)")
    if "the rod moved while it had to rest" in msgs:
        findings.append("the rod moved while it had to rest")
    expect = (scenario or {}).get("expect", {})
    if s["homing"] == "failed" and expect.get("homing", "ok") != "failed":
        findings.append("homing failed")
    if s["failed_allocs"]:
        findings.append(f"{s['failed_allocs']} failed allocation(s) or task creation(s)")
    for key, want in expect.items():
        if key == "homing":
            if s["homing"] != want:
                findings.append(f"expected homing {want}, got {s['homing']}")
            continue
        m = re.match(r"(.+)_(at_least|at_most)$", key)
        if not m:
            notes.append(f"expect.{key} is not understood")
            continue
        name, op = m.groups()
        if name == "stack_peak_pct":
            have = max((100.0 * u / size for u, size in peaks.values()), default=None)
        else:
            have = s.get(name)
        if not isinstance(have, (int, float)):
            notes.append(f"expect.{key}: {name} was not recorded")
        elif (op == "at_least" and have < want) or (op == "at_most" and have > want):
            findings.append(f"{name} is {round(have, 1)}, expected {op.replace('_', ' ')} {want}")
    outcome = result.get("outcome", "")
    if findings:
        s["verdict"] = "fail"
    elif mode == "live" or result.get("finished"):
        s["verdict"] = "pass"
    else:
        s["verdict"] = "incomplete"
        notes.append(f"the scenario did not reach its end: {outcome or 'unknown'} ({result.get('phase', '?')})")
    if result.get("missing_milestones"):
        notes.append("milestones not in this build: " + ", ".join(result["missing_milestones"]))
    s["notes"] = findings + notes
    return s


MILESTONE_LABELS = ("homing pass 1", "homing pass 2", "homing failed", "menu", "preflight", "simple penetration",
                    "play controls", "pattern controls", "stroke engine")


def milestone_labels(scenario=None):
    """The labels `summary.milestones` may list: the built-in ones and the scenario's own."""
    extra = [m.get("label") for m in (scenario or {}).get("milestones", []) if isinstance(m, dict)]
    return set(MILESTONE_LABELS) | {x for x in extra if x}


def inputs_of(d):
    """`inputs` of rad-run/1, `[[t, what, name, value]]`: what the scenario or the
    person did to the controls. Built from the v0 keys, which stay as they are."""
    rows = [[t, "button", "encoder", int(v)] for t, v in d.get("button", [])]
    last = None
    for row in d.get("enc", []):
        if last is not None and row[1] != last:
            rows.append([row[0], "encoder", "encoder", row[1]])
        last = row[1]
    motion = d.get("motion") or {}
    last = None
    for t, knob in zip(motion.get("t", []), motion.get("knob", [])):
        if last is not None and knob != last:
            rows.append([t, "knob", "speed", knob])
        last = knob
    return sorted(rows, key=lambda r: r[0])


def envelope(d, source, scenario, scenario_text, emulator, mode, summary):
    """The v0 dict with the rad-run/1 keys added (v0 keys stay as they are)."""
    sha = source.get("sha", "")
    repo = source.get("repo", "researchanddesire/OSSM")
    d["meta"] = {"commit": sha, "repo": repo,
                 "url": f"https://github.com/{repo}/commit/{sha}" if sha else "",
                 "label": f"{scenario.get('name', 'Live session')} · {sha[:7]}",
                 "scenario": scenario.get("name", "Live session"), "kind": mode}
    d["screen"] = {"w": SCREEN_W, "h": SCREEN_H, "format": "mono1", "uniq": d.get("uniq", []),
                   "frames": d.get("frames", [])}
    d["inputs"] = inputs_of(d)
    run = {"schema": RUN_SCHEMA, "product": PRODUCT, "variant": variant_of(source), "source": source,
           "scenario": {"id": scenario.get("id", "live"), "name": scenario.get("name", "Live session"),
                        "sha256": hashlib.sha256(scenario_text.encode()).hexdigest() if scenario_text else None,
                        "file": scenario if scenario_text else None},
           "emulator": emulator, "mode": mode, "created": now_iso(), "summary": summary}
    run.update(d)
    return run


# -------------------------------------------------------------------- index ----
def index_entry(run, file_name, size=None):
    src, sc = run["source"], run["scenario"]
    sha = src.get("sha", "")
    repo = src.get("repo", "researchanddesire/OSSM")
    entry = {"product": run.get("product", PRODUCT), "variant": run.get("variant") or variant_of(src),
             "id": f"{sha[:7]}-{sc['id']}", "label": f"{sc['name']} · {sha[:7]}", "short": sha[:7],
             "scenario": sc["name"], "kind": run.get("mode", "recorded"), "file": file_name, "base": sha,
             "chip": sha[:7] + (" + changes" if src.get("dirty") else ""),
             "url": f"https://github.com/{repo}/commit/{sha}", "created": run.get("created"),
             "recorder": run["emulator"].get("recorder", []), "summary": run["summary"]}
    if size:
        entry["bytes"] = size
    return entry


def write_index(folder, source=None):
    """(Re)write <folder>/index.json from the run files beside it."""
    runs = []
    for name in sorted(os.listdir(folder)):
        if is_run_file(name):
            run = read_run(os.path.join(folder, name))
            runs.append((run.get("created", ""), index_entry(run, name, os.path.getsize(os.path.join(folder, name))),
                         run["source"]))
    if not runs:
        return None
    runs.sort(key=lambda r: (r[1]["scenario"], r[0]))
    seen, entries = set(), []
    for _, entry, _ in runs:
        if entry["id"] in seen:                   # a .json and a .json.gz of the same run
            continue
        seen.add(entry["id"])
        entries.append(entry)
    index = {"schema": INDEX_SCHEMA, "product": PRODUCT, "source": source or runs[0][2], "first": entries[0]["id"], "runs": entries}
    with open(os.path.join(folder, "index.json"), "w", encoding="utf-8") as f:
        json.dump(index, f, indent=2, ensure_ascii=False)
        f.write("\n")
    return index


# -------------------------------------------------------------------- check ----
def check_file(path, needles=None):
    """-> (problems, warnings, facts). Problems make a run file unfit to share."""
    problems, warnings = [], []
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", encoding="utf-8") as f:
        text = f.read()
    size = len(text.encode("utf-8"))
    try:
        run = json.loads(text)
    except ValueError as e:
        return [f"not JSON: {e}"], warnings, {"bytes": size}
    old = run.get("schema") == OLD_RUN_SCHEMA
    if old:
        warnings.append(f"written as {OLD_RUN_SCHEMA} (before {RUN_SCHEMA}): still read, no longer written")
    elif run.get("schema") != RUN_SCHEMA:
        problems.append(f"schema is {run.get('schema')!r}, not {RUN_SCHEMA!r}")
    elif run.get("product") != PRODUCT:
        problems.append(f"product is {run.get('product')!r}, not {PRODUCT!r}")
    missing = [k for k in V0_KEYS + V1_KEYS + (() if old else RAD_KEYS) if k not in run]
    if missing:
        problems.append("missing keys: " + ", ".join(missing))
    summary = run.get("summary") or {}
    missing = [k for k in SUMMARY_KEYS + (() if old else RAD_SUMMARY_KEYS) if k not in summary]
    if missing:
        problems.append("summary lacks: " + ", ".join(missing))
    if summary.get("verdict") not in ("pass", "fail", "incomplete"):
        problems.append(f"verdict is {summary.get('verdict')!r}")
    for i, frame in enumerate(run.get("uniq", [])):
        if len(frame) != 1368:
            problems.append(f"uniq[{i}] is not a 1024-byte page")
            break
    screen = run.get("screen")
    if not old and "screen" in run:
        if not isinstance(screen, dict) or (screen.get("w"), screen.get("h"), screen.get("format")) != (
                SCREEN_W, SCREEN_H, "mono1"):
            problems.append("screen is not a 128x64 mono1 screen")
        else:
            pages = screen.get("uniq", [])
            if any(len(page) != 1368 for page in pages):
                problems.append("screen.uniq holds a frame that is not a 1024-byte page")
            if any(not (isinstance(f, list) and len(f) == 2 and 0 <= f[1] < len(pages))
                   for f in screen.get("frames", [])):
                problems.append("screen.frames names a frame that screen.uniq does not have")
    if not old and any(not (isinstance(r, list) and len(r) == 4) for r in run.get("inputs") or []):
        problems.append("inputs rows are not [t, what, name, value]")
    if size > MAX_BYTES:
        problems.append(f"{size} bytes: larger than {MAX_BYTES}")
    elif size > WARN_BYTES:
        warnings.append(f"{size} bytes uncompressed: over the 1 MB aim")
    secrets = count_secrets(text, needles or {})
    for flag, n in secrets.items():
        if n:
            problems.append(f"{n} occurrence(s) of the {flag} value from platformio.ini")
    if not needles:
        warnings.append("no platformio.ini given: its credentials were not scanned for")
    forbidden = {name: len(rx.findall(text)) for name, rx in FORBIDDEN.items()}
    for name, n in forbidden.items():
        if n:
            problems.append(f"{n} match(es) for: {name}")
    facts = {"bytes": size, "schema": run.get("schema"), "verdict": summary.get("verdict"), "secrets": secrets, "forbidden": forbidden,
             "scenario": (run.get("scenario") or {}).get("id"), "sha": (run.get("source") or {}).get("sha", "")[:12],
             "notes": summary.get("notes", [])}
    return problems, warnings, facts


# ------------------------------------------------------------------ compare ----
METRICS = [("duration_ms", "Duration (ms)"), ("ram_free_min", "Free RAM, lowest (B)"),
           ("ram_free_min_after_homing", "Free RAM, lowest after homing (B)"),
           ("ram_largest_min", "Largest block, lowest (B)"), ("ram_min_since_boot", "Firmware ram_min (B)"),
           ("failed_allocs", "Failed allocations"), ("restarts", "Restarts"),
           ("endstop_contacts", "End-stop contacts"), ("homing", "Homing"), ("verdict", "Verdict")]


def _fmt(v):
    if v is None:
        return "–"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, (int, float)):
        return f"{v:,}"
    return str(v)


def _delta(a, b):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
        d = b - a
        return f"{d:+,}" if d else "0"
    return "" if a == b else "changed"


def compare_markdown(a, b, name_a="A", name_b="B"):
    """Summary deltas of two runs as a Markdown table (B minus A)."""
    sa, sb = a["summary"], b["summary"]
    lines = [f"| | {name_a} | {name_b} | {name_b} − {name_a} |", "|---|---:|---:|---:|"]
    lines.append(f"| Commit | {a['source'].get('sha', '')[:7]} | {b['source'].get('sha', '')[:7]} | |")
    lines.append(f"| Scenario | {a['scenario']['name']} | {b['scenario']['name']} | |")
    for key, label in METRICS:
        lines.append(f"| {label} | {_fmt(sa.get(key))} | {_fmt(sb.get(key))} | {_delta(sa.get(key), sb.get(key))} |")
    pa, pb = sa.get("stack_peaks") or {}, sb.get("stack_peaks") or {}
    for task in sorted(set(pa) | set(pb), key=lambda n: -max(pa.get(n, [0])[0], pb.get(n, [0])[0])):
        ua, ub = pa.get(task), pb.get(task)
        cell = lambda u: f"{u[0]:,} / {u[1]:,}" if u else "–"
        delta = f"{ub[0] - ua[0]:+,}" if ua and ub and ua[0] != ub[0] else ("0" if ua and ub else "")
        lines.append(f"| Stack peak: {task} | {cell(ua)} | {cell(ub)} | {delta} |")
    return "\n".join(lines) + "\n"


def worst_stack(summary):
    peaks = summary.get("stack_peaks") or {}
    if not peaks:
        return "–"
    name, (used, size) = max(peaks.items(), key=lambda kv: kv[1][0] / kv[1][1])
    return f"{name} {used:,}/{size:,} ({100 * used // size} %)"


def summary_markdown(entries, base=None, title="Emulator runs"):
    """The job summary: one row per run, with the difference from the base
    branch's run of the same scenario when there is one."""
    base = {e["scenario"]: e["summary"] for e in (base or [])}

    def cell(entry, key):
        value = entry["summary"].get(key)
        text = _fmt(value)
        ref = base.get(entry["scenario"], {}).get(key)
        if isinstance(value, (int, float)) and isinstance(ref, (int, float)) and value != ref:
            text += f" ({value - ref:+,})"
        return text

    lines = [f"### {title}", "",
             "| Scenario | Verdict | Firmware time | Free RAM low | Free RAM low after homing | Largest block low | "
             "Failed allocs | Homing | Fullest stack | Emulator time |",
             "|---|---|---:|---:|---:|---:|---:|---|---|---:|"]
    for e in entries:
        s = e["summary"]
        wall = e.get("wall_s")
        lines.append(
            f"| {e['scenario']} | {s['verdict']} | {s['duration_ms'] / 1000:.1f} s | {cell(e, 'ram_free_min')} | "
            f"{cell(e, 'ram_free_min_after_homing')} | {cell(e, 'ram_largest_min')} | {cell(e, 'failed_allocs')} | "
            f"{s['homing']} | {worst_stack(s)} | {f'{wall / 60:.1f} min' if wall else '–'} |")
    lines.append("")
    if base:
        lines.append("Bytes of internal RAM; the figure in brackets is the difference from the base branch's run.")
    else:
        lines.append("Bytes of internal RAM.")
    lines.append("Free RAM low is the heap's low-water mark (it falls lowest while the firmware starts); "
                 "the largest block is sampled once a second.")
    lines.append("Emulator figures compare builds; they are not what a real OSSM reports "
                 "(no radio traffic, no TLS, no HAT).")
    for e in entries:
        if e["summary"].get("notes"):
            lines.append("")
            lines.append(f"**{e['scenario']}**: " + "; ".join(e["summary"]["notes"]))
    return "\n".join(lines) + "\n"
