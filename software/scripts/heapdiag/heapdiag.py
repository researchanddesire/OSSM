#!/usr/bin/env python3
"""Read an OSSM `staging-heapdiag` serial log and explain its internal RAM.

The firmware prints (see software/firmware/src/services/heapDiag.cpp):

  RAD_HEAPT  ms free largest min_ever alloc_blocks free_blocks failures
  RAD_HREG   tag index start end caps free largest min alloc_blocks free_blocks total_blocks
  RAD_HSNAP  tag at_ms free largest blocks dropped   ... RAD_HMAP lines ...   RAD_HSNAP tag end
  RAD_HMAP   tag region addr:size[u|f] ...
  RAD_HTASK  name prio core state stack_base stack_left tcb
  RAD_HTRACE i ccount addr size pc0 .. pcN
  RAD_HFAIL  tick size caps function free largest task   (then a Backtrace: line)
  RAD_HEALTH {...heartbeat...}
  RAD_HMARK  label   (written by the host session script before each checkpoint)

Usage:
  heapdiag.py LOG [LOG...] --elf firmware.elf --out DIR [--addr2line PATH]

Writes DIR/report.md, one SVG heap map per snapshot and DIR/timeline.svg.
No third-party packages; addr2line comes from the PlatformIO Xtensa toolchain.
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import html
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

TOKEN = re.compile(r"(RAD_H[A-Z]+|RAD_HEALTH|Backtrace:)(.*)$")
TLSF_HEADER = 4  # bytes of block header between two adjacent TLSF blocks


@dataclasses.dataclass
class Block:
    addr: int
    size: int
    used: bool
    owner: str = ""
    category: str = ""
    detail: str = ""


@dataclasses.dataclass
class Snapshot:
    tag: str
    seq: int
    at_ms: int
    free: int
    largest: int
    blocks: int
    dropped: int
    mark: str = ""
    lock_us: int = -1
    regions: dict = dataclasses.field(default_factory=lambda: collections.OrderedDict())


@dataclasses.dataclass
class Task:
    name: str
    prio: int
    core: int
    state: int
    stack: int
    left: int
    tcb: int


@dataclasses.dataclass
class Trace:
    addr: int
    size: int
    pcs: list
    frames: list = dataclasses.field(default_factory=list)


def parse(paths):
    data = {
        "timeline": [],
        "regions": [],
        "snapshots": [],
        "tasks": [],
        "traces": {},
        "trace_info": [],
        "failures": [],
        "health": [],
        "trace_dumps": [],
        "task_sets": [],
    }
    task_set = None
    mark = ""
    dump = None
    snap = None
    seq = 0
    last_fail = None
    for path in paths:
        for raw in Path(path).read_text(errors="replace").splitlines():
            m = TOKEN.search(raw)
            if not m:
                continue
            kind, rest = m.group(1), m.group(2).strip()
            parts = rest.split()
            if kind == "RAD_HMARK":
                mark = rest
            elif kind == "RAD_HEAPT" and len(parts) >= 6:
                data["timeline"].append([int(x) for x in parts[:7]])
            elif kind == "RAD_HREG" and len(parts) >= 11:
                data["regions"].append({
                    "tag": parts[0], "index": int(parts[1]), "start": int(parts[2], 16),
                    "end": int(parts[3], 16), "caps": int(parts[4], 16), "free": int(parts[5]),
                    "largest": int(parts[6]), "min": int(parts[7]), "alloc_blocks": int(parts[8]),
                    "free_blocks": int(parts[9]), "total_blocks": int(parts[10]),
                })
            elif kind == "RAD_HSNAP":
                if len(parts) >= 2 and parts[1] == "end":
                    snap = None
                elif len(parts) >= 6:
                    seq += 1
                    snap = Snapshot(parts[0], seq, int(parts[1]), int(parts[2]), int(parts[3]),
                                    int(parts[4]), int(parts[5]), mark,
                                    int(parts[6]) if len(parts) > 6 else -1)
                    data["snapshots"].append(snap)
            elif kind == "RAD_HMAP" and snap and len(parts) >= 2:
                region = int(parts[1])
                blocks = snap.regions.setdefault(region, [])
                for item in parts[2:]:
                    mm = re.fullmatch(r"([0-9a-f]+):(\d+)([uf])", item)
                    if mm:
                        blocks.append(Block(int(mm.group(1), 16), int(mm.group(2)), mm.group(3) == "u"))
            elif kind == "RAD_HTASK" and parts and parts[0] == "end":
                task_set = None
            elif kind == "RAD_HTASK" and len(parts) >= 7:
                # Task names may hold spaces ("Tmr Svc"): the six numbers are the last fields.
                name, numbers = " ".join(parts[:-6]), parts[-6:]
                task = Task(name, int(numbers[0]), int(numbers[1]), int(numbers[2]),
                            int(numbers[3], 16), int(numbers[4]), int(numbers[5], 16))
                data["tasks"].append(task)
                if task_set is None:
                    task_set = {"mark": mark, "after": seq, "tasks": []}
                    data["task_sets"].append(task_set)
                task_set["tasks"].append(task)
            elif kind == "RAD_HTRACE" and len(parts) >= 4:
                addr, size = int(parts[2], 16), int(parts[3])
                pcs = [int(p, 16) for p in parts[4:] if re.fullmatch(r"[0-9a-f]{8}", p)]
                trace = Trace(addr, size, pcs)
                data["traces"][addr] = trace
                if dump is not None:
                    dump["traces"].append(trace)
            elif kind == "RAD_HTRACEINFO":
                data["trace_info"].append(rest)
                if rest.startswith("dump"):
                    dump = {"mark": mark, "info": rest, "traces": []}
                    data["trace_dumps"].append(dump)
                elif rest.startswith("end"):
                    dump = None
            elif kind == "RAD_HFAIL" and len(parts) >= 7:
                last_fail = {"tick": int(parts[0]), "size": int(parts[1]), "caps": parts[2],
                             "function": parts[3], "free": int(parts[4]), "largest": int(parts[5]),
                             "task": parts[6], "backtrace": []}
                data["failures"].append(last_fail)
            elif kind == "Backtrace:" and last_fail is not None and not last_fail["backtrace"]:
                last_fail["backtrace"] = [int(x.split(":")[0], 16) for x in rest.split() if x.startswith("0x")]
            elif kind == "RAD_HEALTH" and rest.startswith("{"):
                try:
                    record = json.loads(rest)
                except ValueError:
                    continue
                if record.get("event") == "heartbeat":
                    data["health"].append(record)
    return data


def xtensa_pc(value):
    """A return address as saved by __builtin_return_address, as a call site."""
    if value == 0:
        return 0
    return ((value & 0x3FFFFFFF) | 0x40000000) - 3


class Symbolizer:
    def __init__(self, elf, tool):
        self.elf = elf
        self.tool = tool
        self.cache = {}

    def resolve(self, pcs):
        todo = sorted({pc for pc in pcs if pc and pc not in self.cache})
        if todo and self.elf and self.tool:
            out = subprocess.run([self.tool, "-pfC", "-e", self.elf] + [hex(pc) for pc in todo],
                                 capture_output=True, text=True).stdout.splitlines()
            for pc, text in zip(todo, out):
                self.cache[pc] = text.strip()
        return [self.cache.get(pc, hex(pc)) for pc in pcs if pc]


# Frames inside the allocator and its wrappers say nothing about the owner.
GENERIC = re.compile(r"^(heap_caps_|__wrap_|ossm_heapdiag_|multi_heap|malloc|calloc|realloc|free|_malloc_r|_calloc_r|_realloc_r|"
                     r"operator new|pvPortMalloc|xQueueGenericCreate|xTaskCreate|prvCreate|esp_mbedtls_mem_calloc|"
                     r"mbedtls_calloc|wifi_malloc|wifi_calloc|wifi_zalloc|calloc_internal|zalloc_internal|"
                     r"nimble_platform_mem|os_mempool|strdup|__ssprint|_svfprintf|std::__|__gnu_cxx|String::|"
                     r"std::vector|std::basic_string|lwip_malloc|mem_malloc|memp_malloc|pbuf_alloc)")

CATEGORIES = [
    ("TLS", re.compile(r"mbedtls|esp_tls|ssl_|x509|esp_crt_bundle|tls_session|transport_ssl", re.I)),
    ("MQTT", re.compile(r"mqtt|outbox", re.I)),
    ("lwIP/sockets", re.compile(r"lwip|tcp_|udp_|netconn|sockets|pbuf|dns|dhcp|etharp|ip4", re.I)),
    ("Wi-Fi", re.compile(r"wifi|net80211|ieee80211|esf_|ppTask|wpa|esp_netif|WiFiManager|WiFiGeneric|wm\.cpp", re.I)),
    ("RAD BLE", re.compile(r"rad_ble|radBle|RadBle|rad-ble|ble_pairing", re.I)),
    ("NimBLE", re.compile(r"nimble|NimBLE|ble_|btdm|esp_bt|hci", re.I)),
    ("Motion", re.compile(r"stroke|Stroke|pattern|homing|FastAccel|stepper|motor|Motion|streaming|drawn", re.I)),
    ("Display/UI", re.compile(r"u8g2|U8G2|display|menu|page|draw|HeaderBar|qrcode", re.I)),
    ("OSSM HAT", re.compile(r"ossmHat|ossm_hat|forceLimit|drive_cap", re.I)),
    ("App", re.compile(r"/src/|OSSM|ossm|pairing|update|serialIdentity|radHil", re.I)),
]

COLORS = {
    "free": "#ffffff", "stack": "#4e79a7", "tcb": "#9cb8d6", "TLS": "#e15759", "MQTT": "#f28e2b",
    "lwIP/sockets": "#edc948", "Wi-Fi": "#b07aa1", "NimBLE": "#59a14f", "RAD BLE": "#8cd17d",
    "Motion": "#ff9da7", "Display/UI": "#9c755f", "OSSM HAT": "#76b7b2", "App": "#bab0ac",
    "unknown": "#5f5f5f",
}


def classify(frames):
    useful = [f for f in frames if f and not GENERIC.match(f.split(" at ")[0])]
    owner = useful[0] if useful else (frames[0] if frames else "?")
    text = " ".join(frames)
    for name, pattern in CATEGORIES:
        if pattern.search(text):
            return name, owner
    return "unknown", owner


def tasks_for(data, snap):
    """The task list printed at the same checkpoint as the snapshot, else the last one before it."""
    sets = data["task_sets"]
    same = [s for s in sets if snap.mark and s["mark"] == snap.mark]
    before = [s for s in sets if s["after"] < snap.seq]
    chosen = same[-1] if same else before[-1] if before else sets[0] if sets else None
    return chosen["tasks"] if chosen else data["tasks"]


# A traced allocation names a block only when the sizes agree: TLSF hands out
# the requested size rounded up, plus a remainder too small to split off.
SIZE_SLACK = 32


def label_blocks(data, symbolizer):
    traces = data["traces"]
    for dump in data["trace_dumps"]:
        for trace in dump["traces"]:
            trace.frames = symbolizer.resolve([xtensa_pc(pc) for pc in trace.pcs])
    for trace in traces.values():
        if not trace.frames:
            trace.frames = symbolizer.resolve([xtensa_pc(pc) for pc in trace.pcs])
    for snap in data["snapshots"]:
        tasks = tasks_for(data, snap)
        stacks = {t.stack: t for t in tasks}
        tcbs = {t.tcb: t for t in tasks}
        # A low-point snapshot is printed after the fact, next to a task list taken
        # later: a task that has ended since may have left its address to another.
        maybe = "" if snap.tag == "now" else "?"
        for blocks in snap.regions.values():
            for b in blocks:
                if not b.used:
                    b.category = "free"
                    continue
                if b.addr in stacks:
                    t = stacks[b.addr]
                    b.category, b.owner = "stack", f"stack{maybe} {t.name}"
                    b.detail = f"{t.left} B never used" if not maybe else "task list taken later"
                elif b.addr in tcbs:
                    b.category, b.owner = "tcb", f"TCB{maybe} {tcbs[b.addr].name}"
                elif b.addr in traces and traces[b.addr].size <= b.size <= traces[b.addr].size + SIZE_SLACK:
                    b.category, b.owner = classify(traces[b.addr].frames)
                    b.detail = " <- ".join(f.split(" at ")[0] for f in traces[b.addr].frames[:4])
                else:
                    b.category, b.owner = "unknown", "not traced"


def pinning(blocks):
    """Used blocks whose removal would create a bigger hole, best first."""
    out = []
    for i, b in enumerate(blocks):
        if not b.used:
            continue
        left = blocks[i - 1].size + TLSF_HEADER if i > 0 and not blocks[i - 1].used else 0
        right = blocks[i + 1].size + TLSF_HEADER if i + 1 < len(blocks) and not blocks[i + 1].used else 0
        if left and right:
            out.append((left + b.size + right, b))
    return sorted(out, key=lambda x: -x[0])


def region_stats(blocks):
    free = [b.size for b in blocks if not b.used]
    used = [b.size for b in blocks if b.used]
    total_free = sum(free)
    largest = max(free) if free else 0
    return {
        "free": total_free, "largest": largest, "free_blocks": len(free), "used_blocks": len(used),
        "used": sum(used), "fragmentation": (1 - largest / total_free) if total_free else 0.0,
    }


def svg_map(snap, path):
    scale = 16  # bytes per pixel
    rows = []
    y = 30
    width = 1200
    for region, blocks in snap.regions.items():
        if not blocks:
            continue
        start = blocks[0].addr
        end = blocks[-1].addr + blocks[-1].size
        rows.append(f'<text x="4" y="{y - 6}" font-size="12">region {region} '
                    f'0x{start:08x}-0x{end:08x} ({(end - start) / 1024:.1f} KB)</text>')
        line_y = y
        for b in blocks:
            offset = (b.addr - start) // scale
            row, x = divmod(offset, width)
            w = max(1, b.size // scale)
            while w > 0:
                piece = min(w, width - x)
                color = COLORS.get(b.category or ("free" if not b.used else "unknown"), "#5f5f5f")
                tip = html.escape(f"0x{b.addr:08x} {b.size} B {b.owner or ('free' if not b.used else '?')} {b.detail}")
                rows.append(f'<rect x="{x}" y="{line_y + row * 22}" width="{piece}" height="18" '
                            f'fill="{color}" stroke="#222" stroke-width="0.2"><title>{tip}</title></rect>')
                if b.size >= 2048 and piece > 40:
                    label = html.escape((b.owner or ("free" if not b.used else "?"))[:piece // 6])
                    rows.append(f'<text x="{x + 2}" y="{line_y + row * 22 + 13}" font-size="10">{label}</text>')
                w -= piece
                x = 0
                row += 1
        span_rows = ((end - start) // scale) // width + 1
        y += span_rows * 22 + 30
    legend_y = y
    lx = 4
    for name, color in COLORS.items():
        rows.append(f'<rect x="{lx}" y="{legend_y}" width="12" height="12" fill="{color}" stroke="#222"/>'
                    f'<text x="{lx + 16}" y="{legend_y + 10}" font-size="11">{html.escape(name)}</text>')
        lx += 110
    header = (f'<text x="4" y="14" font-size="13" font-weight="bold">{html.escape(snap.tag)} at {snap.at_ms} ms: '
              f'{snap.free} B free, largest {snap.largest} B, {snap.blocks} blocks ({scale} B per pixel)</text>')
    Path(path).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width + 10}" height="{legend_y + 30}" '
                          f'font-family="sans-serif">{header}{"".join(rows)}</svg>')


def svg_timeline(timeline, health, path):
    points = [(t[0] / 1000, t[1], t[2], t[3]) for t in timeline]
    if not points:
        points = [(h.get("uptime_ms", 0) / 1000, h.get("ram_free", 0), h.get("ram_largest", 0), h.get("ram_min", 0))
                  for h in health]
    if not points:
        return False
    w, h, pad = 1100, 360, 50
    t0, t1 = points[0][0], max(points[-1][0], points[0][0] + 1)
    top = max(p[1] for p in points) * 1.1 or 1

    def xy(t, v):
        return pad + (t - t0) / (t1 - t0) * (w - 2 * pad), h - pad - v / top * (h - 2 * pad)

    out = []
    for i, (name, color) in enumerate([("free", "#4e79a7"), ("largest block", "#e15759"), ("lowest ever", "#59a14f")]):
        pts = " ".join(f"{xy(p[0], p[i + 1])[0]:.1f},{xy(p[0], p[i + 1])[1]:.1f}" for p in points)
        out.append(f'<polyline fill="none" stroke="{color}" stroke-width="1.5" points="{pts}"/>')
        out.append(f'<text x="{pad + i * 140}" y="20" fill="{color}" font-size="12">{name}</text>')
    for kb in range(0, int(top / 1024) + 1, 8):
        _, yy = xy(t0, kb * 1024)
        out.append(f'<line x1="{pad}" x2="{w - pad}" y1="{yy:.1f}" y2="{yy:.1f}" stroke="#ddd"/>'
                   f'<text x="4" y="{yy + 4:.1f}" font-size="10">{kb} KB</text>')
    out.append(f'<text x="{pad}" y="{h - 10}" font-size="10">{t0:.0f} s</text>'
               f'<text x="{w - pad - 30}" y="{h - 10}" font-size="10">{t1:.0f} s</text>')
    Path(path).write_text(f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" '
                          f'font-family="sans-serif">{"".join(out)}</svg>')
    return True


def report(data, out_dir):
    lines = ["# OSSM internal RAM report", ""]
    if svg_timeline(data["timeline"], data["health"], out_dir / "timeline.svg"):
        lines += ["![timeline](timeline.svg)", ""]
    if data["health"]:
        lines += ["## Heartbeats", "", "| uptime s | mqtt | ble | free | largest | lowest |", "|---|---|---|---|---|---|"]
        previous = None
        for hb in data["health"]:
            key = (hb.get("mqtt"), hb.get("ble"), hb.get("ram_free", 0) // 512, hb.get("ram_largest"))
            if key != previous:
                lines.append(f"| {hb.get('uptime_ms', 0) / 1000:.0f} | {hb.get('mqtt')} | {hb.get('ble')} | "
                             f"{hb.get('ram_free')} | {hb.get('ram_largest')} | {hb.get('ram_min')} |")
                previous = key
        lines.append("")
    for snap in data["snapshots"]:
        name = f"map-{snap.seq:02d}-{snap.tag}.svg"
        svg_map(snap, out_dir / name)
        lines += [f"## Snapshot {snap.seq}: {html.escape(snap.mark or snap.tag)} ({snap.tag}, at {snap.at_ms / 1000:.1f} s)", "",
                  f"{snap.free} B free, largest block {snap.largest} B, {snap.blocks} blocks"
                  + (f", {snap.dropped} not stored" if snap.dropped else "")
                  + (f"; the walk held a heap lock for at most {snap.lock_us} µs" if snap.lock_us >= 0 else "")
                  + ".", "", f"![map]({name})", "",
                  "| region | start | free | largest | free blocks | used blocks | fragmentation |",
                  "|---|---|---|---|---|---|---|"]
        for region, blocks in snap.regions.items():
            if not blocks:
                continue
            st = region_stats(blocks)
            lines.append(f"| {region} | 0x{blocks[0].addr:08x} | {st['free']} | {st['largest']} | {st['free_blocks']} "
                         f"| {st['used_blocks']} | {st['fragmentation']:.0%} |")
        lines.append("")
        by_cat = collections.Counter()
        for blocks in snap.regions.values():
            for b in blocks:
                if b.used:
                    by_cat[b.category] += b.size
        lines += ["Used bytes by owner: " + ", ".join(f"{k} {v}" for k, v in by_cat.most_common()), ""]
        pins = []
        for region, blocks in snap.regions.items():
            pins += [(gain, region, b) for gain, b in pinning(blocks)]
        pins.sort(key=lambda x: -x[0])
        if pins:
            lines += ["Blocks that split free space (hole if freed, block, owner):", "",
                      "| hole if freed | region | address | size | owner | call site |", "|---|---|---|---|---|---|"]
            for gain, region, b in pins[:12]:
                lines.append(f"| {gain} | {region} | 0x{b.addr:08x} | {b.size} | {html.escape(b.owner)} | "
                             f"{html.escape(b.detail)} |")
            lines.append("")
    if data["task_sets"]:
        # A stack's size is its block in a map taken at the same checkpoint (or the next one):
        # a task that ended leaves its address to whatever is allocated there later.
        def size_of(task_set, address):
            for snap in data["snapshots"]:
                if snap.seq > task_set["after"] or (snap.mark and snap.mark == task_set["mark"]):
                    for blocks in snap.regions.values():
                        for b in blocks:
                            if b.addr == address:
                                # A free block there means the map predates the task (or outlived it).
                                return b.size if b.used else None
                    return None
            return None

        lines += ["## Task stacks", "", "Each task once, at the checkpoint where the least of its stack was left.", "",
                  "| task | core | prio | stack | never used | checkpoint |", "|---|---|---|---|---|---|"]
        best = {}
        for task_set in data["task_sets"]:
            for t in task_set["tasks"]:
                key = (t.name, t.stack)
                if key not in best or t.left < best[key][0].left:
                    best[key] = (t, task_set)
        rows = []
        for t, task_set in best.values():
            rows.append((size_of(task_set, t.stack) or 0, t, task_set["mark"]))
        for size, t, mark in sorted(rows, key=lambda r: -r[0]):
            core = "any" if t.core > 1 else t.core
            lines.append(f"| {html.escape(t.name)} | {core} | {t.prio} | {size or '?'} | {t.left} | {html.escape(mark)} |")
        lines.append("")
    dumps = data["trace_dumps"] or ([{"mark": "", "info": "", "traces": list(data["traces"].values())}]
                                    if data["traces"] else [])
    for dump in dumps:
        by_site = collections.defaultdict(lambda: [0, 0, ""])
        for tr in dump["traces"]:
            category, owner = classify(tr.frames)
            by_site[owner][0] += tr.size
            by_site[owner][1] += 1
            by_site[owner][2] = category
        total = sum(tr.size for tr in dump["traces"])
        lines += [f"## Still allocated at the end of trace window: {html.escape(dump['mark'] or 'trace')}", "",
                  f"{len(dump['traces'])} allocations, {total} B ({html.escape(dump['info'])}).", "",
                  "| bytes | count | owner | call site |", "|---|---|---|---|"]
        for site, (size, count, category) in sorted(by_site.items(), key=lambda x: -x[1][0])[:30]:
            lines.append(f"| {size} | {count} | {category} | {html.escape(site)} |")
        lines.append("")
    if data["failures"]:
        lines += ["## Failed allocations", "", "| tick | size | caps | function | free | largest | task |",
                  "|---|---|---|---|---|---|---|"]
        for f in data["failures"]:
            lines.append(f"| {f['tick']} | {f['size']} | {f['caps']} | {f['function']} | {f['free']} | "
                         f"{f['largest']} | {f['task']} |")
        lines.append("")
    (out_dir / "report.md").write_text("\n".join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("logs", nargs="+")
    parser.add_argument("--elf")
    parser.add_argument("--out", required=True)
    parser.add_argument("--addr2line", default=shutil.which("xtensa-esp32-elf-addr2line") or os.path.expanduser(
        "~/.platformio/packages/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-addr2line"))
    args = parser.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    data = parse(args.logs)
    tool = args.addr2line if args.addr2line and Path(args.addr2line).exists() else None
    label_blocks(data, Symbolizer(args.elf, tool))
    for failure in data["failures"]:
        failure["frames"] = Symbolizer(args.elf, tool).resolve(failure["backtrace"])
    report(data, out_dir)
    print(out_dir / "report.md")


if __name__ == "__main__":
    sys.exit(main())
