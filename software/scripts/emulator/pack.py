"""Turn an emulator run folder into one run file for the viewer.

world.jsonl + serial.log (+ tasks.jsonl, symbols.json, result.json) -> a dict
with the viewer's keys (motion, frames, uniq, settings, events, log, health,
enc, button, tasks, grid, heap, heap_total, failures, chapters, start, end,
meta) plus `ram` (free internal RAM at 4 Hz). ossm_emu.py adds the
`rad-run/1` envelope (schema, source, scenario, emulator, mode, created,
summary). All times are firmware milliseconds (FreeRTOS tick).

Memory is charged to the task that allocated it (a task's stack and TCB to
the task itself, although its creator allocates them), and stays charged to a
task after it is deleted until somebody frees it. Only internal 8-bit heaps
count. Ownership needs the `heap` recorder; with `stacks` only, tasks carry
their life cycle, states, stack use and CPU share.
"""
import bisect
import collections
import json
import os
import re
import subprocess

MALLOC_CAP_8BIT, MALLOC_CAP_INTERNAL = 0x4, 0x800
NO_AFFINITY = 0x7FFFFFFF
MILLIS_OFFSET = 204           # millis() = tick + 204 ms until a run's own health lines say otherwise

ALLOC_FN = re.compile(
    r"^(multi_heap_|heap_caps_|tlsf_|malloc|calloc|realloc|free|_malloc_r|_calloc_r|_realloc_r|"
    r"operator new|operator delete|pvPortMalloc|vPortFree|strdup|_strdup_r|__strdup|"
    r"__gnu_cxx::new_allocator|std::allocator|std::__new_allocator|std::_Vector_base|"
    r"std::__cxx11::basic_string<.*>::|std::vector<.*>::_M_realloc_insert|std::vector<.*>::reserve|"
    r"xQueueGenericCreate|xTaskCreatePinnedToCore|prvCreate|xRingbufferCreate|xEventGroupCreate|"
    r"xQueueCreateMutex|xSemaphoreCreate|npl_freertos_|ble_npl_|os_mempool_|mem_malloc|mem_calloc|"
    r"wifi_malloc|wifi_calloc|wifi_zalloc|wifi_realloc|esp_event_loop_create|"
    r"String::changeBuffer|String::reserve|String::copy|String::concat|String::init|String::move|"
    r"String::operator=|String::String)")
SOURCE_ROOT = re.compile(r"^.*/(\.pio/libdeps/[^/]+/|framework-arduinoespressif32/|framework-espidf/components/|"
                         r"software/firmware/|packages/[^/]+/)")
# Chapters of recordings made before scenarios named their own (label -> chapter).
LEGACY_CHAPTERS = [("Homing", "homing pass 1"), ("Menu", "menu"), ("Stroking", "speed knob turned up"),
                   ("Pattern", "button double press: pattern page"), ("Faster", "speed knob turned further up"),
                   ("Shorter", "encoder: stroke down to 30 %"), ("Setting", "button pressed: next setting"),
                   ("Stop", "speed knob back to zero"), ("Menu", "back on the menu")]
LEGACY_ENCODER = {"encoder: one row down": [(0, 6)], "encoder: one row up": [(0, -6)],
                  "encoder: stroke up to 60 %": [(50 * i, 4) for i in range(30)],
                  "encoder: stroke down to 30 %": [(50 * i, -2) for i in range(30)]}


def read_jsonl(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path, errors="replace") as f:
        for line in f:
            try:
                out.append(json.loads(line))
            except ValueError:
                pass          # a run that was cut off ends in half a line
    return out


def clean_location(loc):
    loc = SOURCE_ROOT.sub("", loc)
    loc = re.sub(r" \(discriminator \d+\)", "", loc)
    if loc.startswith("/"):                      # never carry a host path into a run file
        loc = "/".join(loc.split("/")[-2:])
    return loc


def parse_serial(path, restarts=()):
    """-> (health lines, Arduino log rows, IDF log rows, number of boots).

    restarts: when the run went on after a restart, in firmware ms since it
    began. The log's own times start at 0 again there."""
    health, arduino, idf, sched, last_ms, boots, base = [], [], [], False, 0, 0, 0
    if not os.path.exists(path):
        return health, arduino, idf, boots
    with open(path, errors="replace") as f:
        for line in f:
            line = line.rstrip()
            if line.startswith("RAD_HEALTH "):
                try:
                    row = json.loads(line[11:])
                    last_ms = row["uptime_ms"] = row["uptime_ms"] + base
                    health.append(row)
                except (ValueError, KeyError):
                    pass
                continue
            if re.match(r"(ets \w+ \d+ \d{4}|rst:0x)", line):
                boots += 1 if line.startswith("rst:0x") else 0
                base = restarts[boots - 2] if 2 <= boots <= len(restarts) + 1 else 0
                sched, last_ms = False, base
                continue
            if "Starting scheduler on APP CPU" in line:
                sched = True
                continue
            m = re.match(r"\[\s*(\d+)\]\[([EWID])\]\[([^\]]+)\] [^:]*\(\): (.*)", line)
            if m:
                last_ms = int(m.group(1)) + base
                arduino.append([last_ms, m.group(2), m.group(3).split(":")[0], m.group(4)])
                continue
            m = re.match(r"([EWI]) \((\d+)\) ([^:]+): (.*)", line)
            if m and sched and not m.group(4).startswith("queue free spaces"):
                idf.append([last_ms, m.group(1), m.group(3), m.group(4)])
    return health, arduino, idf, boots


def symbolize(pcs, run_dir, elf, addr2line):
    """{address: (function, location)} from the run's symbols.json, or addr2line."""
    sym = {}
    path = os.path.join(run_dir, "symbols.json")
    if os.path.exists(path):
        for pc, (fn, loc) in json.load(open(path)).items():
            sym[int(pc)] = (fn, clean_location(loc))
    missing = [pc for pc in pcs if pc not in sym]
    if missing and elf and addr2line:
        for chunk in range(0, len(missing), 2000):
            part = missing[chunk:chunk + 2000]
            out = subprocess.run([addr2line, "-f", "-C", "-e", elf] + [hex(p) for p in part],
                                 capture_output=True, text=True).stdout.splitlines()
            for i, pc in enumerate(part):
                if 2 * i + 1 < len(out):
                    sym[pc] = (out[2 * i], clean_location(out[2 * i + 1]))
    return sym


def short(fn):
    fn = re.sub(r"\(.*\)$", "", fn)
    return fn if len(fn) <= 70 else fn[:67] + "..."


def pack_run(run_dir, elf=None, addr2line=None):
    d = {"motion": {"t": [], "x": [], "cur": [], "knob": []}, "frames": [], "uniq": [],
         "settings": [], "events": [], "log": [], "health": [], "enc": [], "button": [], "ram": []}

    # ------------------------------------------------------------- world ----
    seen, hticks = {}, []
    enc_rec, btn_rec, chapters, speeds = [], [], [], []
    ram_low = None
    for e in read_jsonl(os.path.join(run_dir, "world.jsonl")):
        k, t = e.pop("k", None), e.pop("t", 0)
        if k == "m":
            m = d["motion"]
            m["t"].append(t); m["x"].append(e["x"]); m["cur"].append(e["cur"]); m["knob"].append(e["knob"])
        elif k == "f":
            i = seen.setdefault(e["b"], len(seen))
            if i == len(d["uniq"]):
                d["uniq"].append(e["b"])
            d["frames"].append([t, i])
        elif k == "s":
            d["settings"].append([t, e["speed"], e["stroke"], e["sensation"], e["depth"]])
        elif k == "r":
            d["ram"].append([t, e["free"]])
            if "low" in e:
                ram_low = e["low"] if ram_low is None else min(ram_low, e["low"])
        elif k == "h":
            hticks.append(t)
        elif k == "n":
            enc_rec.append([t, e["pos"]])
        elif k == "b":
            btn_rec.append([t, e["v"]])
        elif k == "c":
            chapters.append([e["name"], t])
        elif k == "v":
            speeds.append([t, e["wall"], e["speed"]])
        elif k == "e":
            d["events"].append({"t": t, "msg": e["msg"]})

    if enc_rec or btn_rec or chapters:
        d["enc"] = [[0, 0]] + enc_rec
        d["button"] = btn_rec
    else:
        # Recordings from before the world wrote encoder and button records:
        # rebuilt from the scenario's labelled actions.
        pos, enc = 0, [[0, 0]]
        for e in d["events"]:
            for dt, delta in LEGACY_ENCODER.get(e["msg"], []):
                pos += delta
                enc.append([e["t"] + dt, pos])
            if e["msg"] == "button pressed":
                d["button"].append([e["t"], 1])
            if e["msg"] == "button released":
                d["button"].append([e["t"], 0])
        d["enc"] = sorted(enc)

    # ------------------------------------------------------------ serial ----
    health, arduino, idf, boots = parse_serial(
        os.path.join(run_dir, "serial.log"),
        [e["t"] for e in d["events"] if e["msg"] == "firmware restarted"])
    pairs = list(zip([h["uptime_ms"] for h in health], hticks))
    n = len(pairs)
    a, b = 1.0, float(MILLIS_OFFSET)
    if n >= 2:
        sx = sum(p[0] for p in pairs); sy = sum(p[1] for p in pairs)
        sxx = sum(p[0] ** 2 for p in pairs); sxy = sum(p[0] * p[1] for p in pairs)
        if n * sxx != sx * sx:
            a = (n * sxy - sx * sy) / (n * sxx - sx * sx); b = (sy - a * sx) / n
    fit = lambda ms: round(a * ms + b)
    for h in health:
        if "ram_free" in h:
            d["health"].append([fit(h["uptime_ms"]), h["ram_free"], h["ram_largest"], h["ram_min"]])
    log = [[fit(t), lvl, src, msg[:160]] for t, lvl, src, msg in arduino if lvl in "EWI"]
    log += [[fit(t), lvl, src, msg[:160]] for t, lvl, src, msg in idf]
    d["log"] = sorted(log, key=lambda l: l[0])

    # ------------------------------------------------------------- tasks ----
    recs = read_jsonl(os.path.join(run_dir, "tasks.jsonl"))
    internal, heap_total = set(), 0
    for r in recs:
        if r["k"] == "H":
            for h in r["heaps"]:
                handle, start, end, caps = h[0], h[1], h[2], h[3:]
                u = caps[0] | caps[1] | caps[2]
                if u & MALLOC_CAP_INTERNAL and u & MALLOC_CAP_8BIT and handle not in internal:
                    internal.add(handle)
                    heap_total += end - start

    pcs = sorted({pc if i == 0 else pc - 1 for r in recs for i, pc in enumerate(r.get("bt", []))})
    SYM = symbolize(pcs, run_dir, elf, addr2line)

    def site(bt):
        frames = [SYM.get(pc if i == 0 else pc - 1, ("??", "??")) for i, pc in enumerate(bt)]
        for fn, loc in frames:
            if not ALLOC_FN.match(fn) and "heap/" not in loc and "newlib" not in loc:
                return f"{short(fn)} · {loc.split('/')[-1]}"
        return f"{short(frames[-1][0])}" if frames else "?"

    inst = []                    # task instances
    by_tcb, last_tcb = {}, {}
    STARTUP = 0                  # instance 0: memory allocated before any task ran
    inst.append({"name": "startup", "core": -1, "prio": 0, "stack": 0, "t0": 0, "t1": None, "by": -1,
                 "kind": "startup", "run": 1, "hwm": None, "static": True})
    owner = {}                   # ptr -> [instance, size, kind, site]
    live = collections.defaultdict(lambda: [0, 0])     # instance -> [heap, stack+tcb]
    site_ids, sites = {}, []
    site_stat = collections.defaultdict(lambda: [0, 0, 0, 0])   # (inst, site) -> count, bytes, live, peak
    failures = []
    grid, series = [], collections.defaultdict(dict)   # instance -> {i0, st, su, hp, sk, cpu}
    hwm = collections.defaultdict(list)
    heap_rows = []
    cpu_rows = []
    heap_recorded = False

    def who(tcb):
        if tcb == 0:
            return STARTUP
        return by_tcb.get(tcb, last_tcb.get(tcb, STARTUP))

    def site_id(bt):
        s = site(bt)
        if s not in site_ids:
            site_ids[s] = len(sites)
            sites.append(s)
        return site_ids[s]

    def add_block(p, i, size, kind, sid):
        owner[p] = [i, size, kind, sid]
        live[i][0 if kind == "heap" else 1] += size
        if sid is not None:
            st = site_stat[(i, sid)]
            st[0] += 1; st[1] += size; st[2] += size; st[3] = max(st[3], st[2])

    def drop_block(p):
        blk = owner.pop(p, None)
        if blk is None:
            return
        i, size, kind, sid = blk
        live[i][0 if kind == "heap" else 1] -= size
        if sid is not None:
            site_stat[(i, sid)][2] -= size

    def move_block(p, to, kind):
        blk = owner.get(p)
        if blk is None:
            return 0
        drop_block(p)
        add_block(p, to, blk[1], kind, None)
        return blk[1]

    for r in recs:
        k = r["k"]
        if k == "a":
            heap_recorded = True
            if r["h"] in internal:
                add_block(r["p"], who(r["o"]), r["n"], "heap", site_id(r["bt"]))
        elif k == "r":
            old = owner.get(r["old"])
            drop_block(r["old"])
            if r["h"] in internal:
                add_block(r["p"], old[0] if old else who(r["o"]), r["n"], "heap", site_id(r["bt"]))
        elif k == "x":
            drop_block(r["p"])
        elif k == "tc":
            i = len(inst)
            core = r["core"]
            name = r["name"]
            n_same = sum(1 for x in inst if x["name"] == name)
            inst.append({"name": name, "core": -1 if core == NO_AFFINITY else core, "prio": r["prio"],
                         "stack": r["stack"], "t0": r["t"], "t1": None, "by": who(r["by"]),
                         "run": n_same + 1, "hwm": None})
            by_tcb[r["tcb"]] = i
            last_tcb[r["tcb"]] = i
            stack_heap = move_block(r["lo"], i, "stack")
            move_block(r["tcb"], i, "stack")
            inst[i]["static"] = stack_heap == 0
        elif k == "td":
            i = by_tcb.pop(r["tcb"], None)
            if i is not None:
                inst[i]["t1"] = r["t"]
                inst[i]["hwm"] = inst[i]["stack"] - r["hwm"]
                inst[i]["deleted_by"] = who(r["by"])
        elif k == "tf":
            failures.append({"t": r["t"], "kind": "task", "task": who(r["by"]), "name": r["name"],
                             "size": r["stack"], "site": sites[site_id(r["bt"])]})
        elif k == "af":
            failures.append({"t": r["t"], "kind": "alloc", "task": who(r["o"]), "size": r["n"],
                             "caps": r["caps"], "site": sites[site_id(r["bt"])]})
        elif k == "ts":
            gi = len(grid)
            grid.append(r["t"])
            alive = {}
            for tcb, state, used in r["s"]:
                i = by_tcb.get(tcb)
                if i is not None:
                    alive[i] = (state, used)
            for i in set(alive) | {i for i, v in live.items() if v[0] or v[1]}:
                s = series[i]
                if "i0" not in s:
                    s.update(i0=gi, st=[], su=[], hp=[], sk=[], cpu=[])
                while s["i0"] + len(s["st"]) < gi:       # gap: memory only
                    for key in ("st", "su", "cpu"):
                        s[key].append(None)
                    s["hp"].append(s["hp"][-1] if s["hp"] else 0)
                    s["sk"].append(s["sk"][-1] if s["sk"] else 0)
                st, used = alive.get(i, (None, None))
                s["st"].append(st)
                s["su"].append(used)
                s["hp"].append(live[i][0])
                s["sk"].append(live[i][1])
                s["cpu"].append(None)
        elif k == "hw":
            for tcb, never in r["s"]:
                i = by_tcb.get(tcb)
                if i is not None:
                    peak = inst[i]["stack"] - never
                    if not hwm[i] or hwm[i][-1][1] != peak:
                        hwm[i].append([r["t"], peak])
        elif k == "hp":
            free = sum(h[1] for h in r["heaps"] if h[0] in internal)
            largest = max((h[2] for h in r["heaps"] if h[0] in internal), default=0)
            nfree = sum(h[3] for h in r["heaps"] if h[0] in internal)
            heap_rows.append([r["t"], free, largest, nfree])
        elif k == "c":
            row, row1 = {}, {}                           # row1: the share that ran on core 1
            for core in ("c0", "c1"):
                counts = r[core]
                total = sum(counts.values())
                for tcb, nn in counts.items():
                    i = who(int(tcb))
                    row[i] = row.get(i, 0) + 100.0 * nn / total if total else 0
                    if core == "c1":
                        row1[i] = row1.get(i, 0) + 100.0 * nn / total if total else 0
            cpu_rows.append([r["t"], row, row1])

    # CPU buckets onto the sample grid (nearest sample at or after the bucket start)
    if grid:
        for t, row, row1 in cpu_rows:
            gi = min(bisect.bisect_left(grid, t), len(grid) - 1)
            for i, pct in row.items():
                s = series.get(i)
                if s and s["i0"] <= gi < s["i0"] + len(s["cpu"]):
                    s["cpu"][gi - s["i0"]] = round(pct)
                    if inst[i]["core"] == -1:            # not pinned: say how much of it was on core 1
                        s.setdefault("cpu1", [None] * len(s["cpu"]))[gi - s["i0"]] = round(row1.get(i, 0))

        # A task that is alive in a sampled 100 ms bucket and was never seen running used 0 %.
        sampled = {min(bisect.bisect_left(grid, t), len(grid) - 1) for t, _, _ in cpu_rows}
        for i, s in series.items():
            for j, st in enumerate(s["st"]):
                if st is not None and s["cpu"][j] is None and s["i0"] + j in sampled:
                    s["cpu"][j] = 0
                    if "cpu1" in s:
                        s["cpu1"][j] = 0

    # Task states are read from inside StepperTask (manageSteppers drives the
    # samples), so it is "running" in every sample. Use its CPU samples, which are
    # taken from the other core, instead: it runs a step and sleeps (vTaskDelay).
    for i, x in enumerate(inst):
        s = series.get(i)
        if x["name"] == "StepperTask" and s:
            s["st"] = [None if st is None else (0 if (c or 0) > 0 else 2) for st, c in zip(s["st"], s["cpu"])]
            x["note"] = "states inferred from CPU samples"

    for i, x in enumerate(inst):
        x["id"] = i
        if x.get("hwm") is None and hwm.get(i):
            x["hwm"] = hwm[i][-1][1]
        stats = sorted(((sid, v) for (ii, sid), v in site_stat.items() if ii == i), key=lambda kv: -kv[1][3])
        x["sites"] = [[sites[sid], v[0], v[1], v[2], v[3]] for sid, v in stats[:10]]
        x["allocs"] = sum(v[0] for (ii, _), v in site_stat.items() if ii == i)
        x["alloc_bytes"] = sum(v[1] for (ii, _), v in site_stat.items() if ii == i)
        x["hwm_t"] = hwm.get(i, [])
        s = series.get(i)
        x["series"] = s if s else None

    d["tasks"] = inst if recs else []
    d["grid"] = grid
    d["heap"] = heap_rows
    d["heap_total"] = heap_total
    d["failures"] = failures

    ev = {e["msg"]: e["t"] for e in reversed(d["events"])}
    if not chapters:
        chapters = [[c, ev[label]] for c, label in LEGACY_CHAPTERS if label in ev]
    d["chapters"] = sorted([["Boot", 0]] + chapters, key=lambda c: c[1])
    d["start"] = 0
    d["end"] = max([ev.get("end of run", 0)] + d["motion"]["t"][-1:] + grid[-1:])
    d["meta"] = {}

    facts = {"boots": boots, "health_last": health[-1] if health else None, "speeds": speeds, "ram_low": ram_low,
             "tasks_recorded": bool(recs), "heap_recorded": heap_recorded, "open_blocks": len(owner),
             "sites": len(sites), "cpu_rows": len(cpu_rows)}
    return d, facts
