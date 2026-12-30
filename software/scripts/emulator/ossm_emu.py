#!/usr/bin/env python3
"""OSSM firmware emulator runs: build any commit, play a scenario against it
under Espressif QEMU, and write run files a viewer can replay.

  ossm_emu.py doctor                              what is installed
  ossm_emu.py build --ref <branch|tag|sha>        build + 16 MB image (+ primed image)
  ossm_emu.py run --ref <ref> --scenario <id|file> --out <dir> [--tasks]
  ossm_emu.py serve --ref <ref>                   live mode over WebSocket
  ossm_emu.py client ws://127.0.0.1:8765/live     a test client for live mode
  ossm_emu.py check <run files or folders>        schema, verdict, secret scan
  ossm_emu.py compare <run A> <run B>             summary deltas, Markdown
  ossm_emu.py summary <folder>                    the table of a folder of runs
  ossm_emu.py index <folder>                      rewrite index.json
  ossm_emu.py fetch-base --branch staging --out <folder>   a branch's newest CI run files

See README.md in this folder.
"""
import argparse
import json
import os
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "gdbside"))

import build as builder      # noqa: E402
import emulator              # noqa: E402
import pack                  # noqa: E402
import runfile               # noqa: E402
import scenario as scn       # noqa: E402

SCENARIOS = os.path.join(HERE, "scenarios")


def load_scenario(spec):
    path = spec if os.path.exists(spec) else os.path.join(SCENARIOS, f"{spec}.scenario.json")
    if not os.path.exists(path):
        have = sorted(f[:-len(".scenario.json")] for f in os.listdir(SCENARIOS) if f.endswith(".scenario.json"))
        raise SystemExit(f"no scenario {spec!r}; built in: {', '.join(have)}")
    with open(path, encoding="utf-8") as f:
        text = f.read()
    try:
        return scn.validate(json.loads(text)), text
    except (ValueError, scn.ScenarioError) as e:
        raise SystemExit(f"{path}: {e}")


def get_build(args):
    """The build folder for --build, or for --ref (built now if it is not there)."""
    if getattr(args, "build", None):
        if not os.path.exists(os.path.join(args.build, "build.json")):
            raise SystemExit(f"{args.build} is not a build folder (no build.json)")
        return builder.load(builder.check_debug_info(args.build))
    ref = getattr(args, "ref", None) or "HEAD"
    try:
        found = builder.find_build(ref, args.env)
        if not found:
            found = builder.build(ref, args.env, jobs=args.jobs)
        return builder.load(builder.check_debug_info(found))
    except builder.BuildError as e:
        raise SystemExit(str(e))


def start_kind(args, scenario):
    """Which start a run records: "first", the first start of a new image (--first-start, or the
    scenario's boot.primed false), or "normal", a start of the primed image. The two differ: on a
    first start the firmware starts its communication only after homing."""
    first = getattr(args, "first_start", False) or not (scenario or {}).get("boot", {}).get("primed", True)
    return "first" if first else "normal"


def boot_image(info, args, scenario):
    """The flash image a run boots. A normal start comes from the primed image, or from the one with a
    stored drawing when the scenario asks for it (boot.stored_drawing)."""
    if start_kind(args, scenario) == "first":
        return info["flash"]
    return builder.prime(info["dir"], stored_drawing=(scenario or {}).get("boot", {}).get("stored_drawing", False))


def emulator_info(tools, args, recorder, result, facts, scenario=None):
    info = emulator.tool_versions(tools)
    speeds = [s[2] for s in facts.get("speeds", [])]
    info.update({
        "tools": emulator.tooling_revision(),
        "icount": icount_text(args),
        "seed": args.seed, "recorder": recorder, "start": start_kind(args, scenario),
        "wall_s": result.get("wall_s"),
        "speed": round(sum(speeds) / len(speeds)) if speeds else None,   # firmware ms per wall second
    })
    return info


def addr2line():
    """Only needed for run folders without symbols.json (recorded by the earlier tools)."""
    path = os.environ.get("XTENSA_ADDR2LINE") or os.path.join(
        os.environ.get("PLATFORMIO_CORE_DIR") or os.path.expanduser("~/.platformio"),
        "packages/toolchain-xtensa-esp32/bin/xtensa-esp32-elf-addr2line")
    return path if os.path.exists(path) else None


def finish_run(raw, info, tools, args, scenario, scenario_text, recorder, result, mode="recorded"):
    """Pack a raw run folder into a v1 run (scrubbed of the build's credentials)."""
    d, facts = pack.pack_run(raw, info.get("elf"), addr2line())
    summary = runfile.summarize(d, facts, result, scenario, mode)
    source = {k: info[k] for k in ("repo", "ref", "sha", "env", "dirty", "elf_sha256", "build") if k in info}
    for key, env in (("pr", "OSSM_EMU_PR"), ("run_url", "OSSM_EMU_RUN_URL")):
        if os.environ.get(env):
            source[key] = int(os.environ[env]) if key == "pr" else os.environ[env]
    run = runfile.envelope(d, source, scenario or {}, scenario_text,
                           emulator_info(tools, args, recorder, result, facts, scenario), mode, summary)
    run, replaced = runfile.scrub(run, needles_of(firmware_dirs_of(info)))
    if replaced:
        run["summary"]["notes"].append(f"{replaced} credential value(s) removed from the firmware's log lines")
    return run


def firmware_dirs_of(info):
    """The firmware folders whose platformio.ini to read for the credential scan: the checkout the
    build came from (CI builds a second checkout, so it can be another commit than this tooling's),
    its worktree under the emulator home, and this repository's own."""
    found = []
    for root in (info.get("source_dir"), os.path.join(emulator.home(), "src", info.get("sha", "")[:12]), None):
        try:
            path = builder.firmware_dir(root or builder.repo_root())
        except builder.BuildError:
            continue
        if path not in found:
            found.append(path)
    return found


def needles_of(folders):
    """secret_needles of several firmware folders, as one."""
    needles = {}
    for folder in folders:
        for flag, values in runfile.secret_needles(folder).items():
            needles.setdefault(flag, set()).update(values)
    return needles


def print_summary(run):
    s = run["summary"]
    peaks = s.get("stack_peaks") or {}
    print(f"verdict {s['verdict']}: {run['scenario']['name']} on {run['source'].get('sha', '')[:7]}, "
          f"{s['duration_ms'] / 1000:.1f} s firmware in {run['emulator'].get('wall_s') or 0:.0f} s")
    print(f"  free RAM low {runfile._fmt(s['ram_free_min'])} B ({runfile._fmt(s.get('ram_free_min_after_homing'))} B "
          f"after homing), largest block low {runfile._fmt(s['ram_largest_min'])} B, "
          f"firmware ram_min {runfile._fmt(s['ram_min_since_boot'])} B")
    print(f"  homing {s['homing']}, end-stop contacts {s['endstop_contacts']}, failed allocations "
          f"{runfile._fmt(s['failed_allocs'])}, restarts {s['restarts']}, fullest stack {runfile.worst_stack(s)}"
          f"{f' of {len(peaks)} tasks' if peaks else ''}")
    for note in s["notes"]:
        print(f"  note: {note}")


# ----------------------------------------------------------------- commands ----
def icount_text(args):
    return None if args.no_icount else emulator.ICOUNT


def cmd_doctor(args):
    tools = emulator.find_tools()
    versions = emulator.tool_versions(tools)
    if tools["pio"]:
        versions["pio"] = (emulator._first_line([tools["pio"], "--version"]) or "").replace("PlatformIO Core, version ", "")
    ok = True
    for name in ("qemu", "gdb", "pio"):
        print(f"{name:5} {tools[name] or 'NOT FOUND'}  {versions.get(name) or ''}")
        ok = ok and bool(tools[name])
    if versions.get("qemu") and emulator.QEMU_RELEASE not in versions["qemu"]:
        print(f"note: runs were validated with QEMU {emulator.QEMU_RELEASE}")
    print(f"home  {emulator.home()}")
    return 0 if ok else 1


def cmd_build(args):
    try:
        if args.elf:
            if not (args.flash and args.sha):
                raise SystemExit("--elf goes with --flash and --sha")
            path = builder.import_build(args.elf, args.flash, args.sha, args.env, args.ref_name, primed=args.primed)
        else:
            path = builder.build(args.ref, args.env, args.jobs, source=args.source, ref_name=args.ref_name,
                                 force=args.force)
        if not args.no_prime:
            builder.prime(path)
    except (builder.BuildError, emulator.EmulatorError) as e:
        raise SystemExit(str(e))
    print(path)
    return 0


def cmd_run(args):
    scenario, text = load_scenario(args.scenario)
    info = get_build(args)
    tools = emulator.find_tools()
    limits = scenario.get("limits", {})
    primed = start_kind(args, scenario) == "normal"
    try:
        flash = boot_image(info, args, scenario)
    except (builder.BuildError, emulator.EmulatorError) as e:
        raise SystemExit(str(e))
    stacks = not args.no_stacks
    recorder = ["world"] + (["stacks"] if stacks or args.tasks else []) + (["heap"] if args.tasks else [])
    raw = args.raw or os.path.join(emulator.home(), "runs", info["sha"][:12],
                                   f"{scenario['id']}-{time.strftime('%Y%m%d-%H%M%S')}")
    os.makedirs(args.out, exist_ok=True)
    print(f"run {scenario['id']} on {info['sha'][:12]} ({'normal' if primed else 'first'} start), "
          f"recording {'+'.join(recorder)}; raw files in {raw}", flush=True)
    session = emulator.Session(tools, flash, info["elf"], raw, scenario=scenario,
                               end_tick=int(args.firmware_ms or limits.get("firmware_ms", 120000)),
                               wall_s=float(args.wall_s or limits.get("wall_s", 5400)),
                               stacks=stacks, heap=args.tasks, icount=not args.no_icount, seed=args.seed,
                               gdb_port=args.gdb_port)
    try:
        result = session.start().wait()
    except emulator.EmulatorError as e:
        raise SystemExit(str(e))
    run = finish_run(raw, info, tools, args, scenario, text, recorder, result)
    name = f"{scenario['id']}{runfile.RUN_SUFFIX}" + (".gz" if args.gzip else "")
    size = runfile.write_run(run, os.path.join(args.out, name))
    runfile.write_index(args.out)
    print_summary(run)
    print(f"wrote {os.path.join(args.out, name)} ({size:,} bytes of JSON) and index.json")
    return {"pass": 0, "fail": 1, "incomplete": 2}[run["summary"]["verdict"]]


def cmd_pack(args):
    """Pack a raw run folder again (also one recorded by the earlier tools)."""
    scenario, text = load_scenario(args.scenario) if args.scenario else ({}, "")
    info = builder.load(args.build) if args.build else {"repo": "researchanddesire/OSSM", "sha": args.sha or "",
                                                        "ref": args.sha or "", "env": "staging", "dirty": False,
                                                        "elf": args.elf}
    result_path = os.path.join(args.raw, "result.json")
    result = json.load(open(result_path)) if os.path.exists(result_path) else {"finished": args.finished}
    d, _ = pack.pack_run(args.raw, info.get("elf"), addr2line())
    recorder = ["world"] + (["stacks"] if d["tasks"] else []) + (["heap"] if any(t["allocs"] for t in d["tasks"]) else [])
    args.no_icount, args.seed = False, 1
    run = finish_run(args.raw, info, emulator.find_tools(), args, scenario, text, recorder, result, args.mode)
    size = runfile.write_run(run, args.out)
    print_summary(run)
    print(f"wrote {args.out} ({size:,} bytes of JSON)")
    return 0


def run_files(paths):
    files = []
    for p in paths:
        if os.path.isdir(p):
            files += [os.path.join(p, f) for f in sorted(os.listdir(p))
                      if runfile.is_run_file(f)]
        else:
            files.append(p)
    return files


def cmd_check(args):
    folders = []
    for root in (args.firmware_dir or []) + [None]:
        try:
            folders.append(builder.firmware_dir(root or builder.repo_root()))
        except builder.BuildError:
            if root and os.path.exists(os.path.join(root, "platformio.ini")):
                folders.append(root)
            elif root:
                raise SystemExit(f"{root} holds no platformio.ini")
    needles = needles_of(folders)
    files = run_files(args.paths)
    if not files:
        raise SystemExit("no run files")
    bad = 0
    for path in files:
        problems, warnings, facts = runfile.check_file(path, needles)
        secrets = ", ".join(f"{k} {v}" for k, v in facts.get("secrets", {}).items()) or "not scanned"
        print(f"{path}: {facts.get('scenario')} {facts.get('sha')} verdict {facts.get('verdict')}, "
              f"{facts['bytes']:,} bytes, credential matches: {secrets}")
        for w in warnings:
            print(f"  warning: {w}")
        for p in problems:
            print(f"  PROBLEM: {p}")
        if problems or (args.strict and facts.get("verdict") != "pass"):
            bad += 1
    print(f"{len(files) - bad} of {len(files)} run file(s) fit to share" + (" and passing" if args.strict else ""))
    return 1 if bad else 0


def cmd_compare(args):
    a, b = runfile.read_run(args.a), runfile.read_run(args.b)
    text = runfile.compare_markdown(a, b, args.name_a, args.name_b)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(text)
    print(text, end="")
    return 0


def load_entries(folder):
    index_path = os.path.join(folder, "index.json")
    if not os.path.exists(index_path):
        runfile.write_index(folder)
    if not os.path.exists(index_path):
        return []
    with open(index_path, encoding="utf-8") as f:
        entries = json.load(f)["runs"]
    for e in entries:
        path = os.path.join(folder, e["file"])
        if os.path.exists(path):
            e["wall_s"] = runfile.read_run(path)["emulator"].get("wall_s")
    return entries


def cmd_summary(args):
    entries = load_entries(args.folder)
    if not entries:
        raise SystemExit(f"no runs in {args.folder}")
    base = load_entries(args.base) if args.base and os.path.isdir(args.base) else None
    text = runfile.summary_markdown(entries, base, args.title)
    if args.out:
        with open(args.out, "a", encoding="utf-8") as f:
            f.write(text)
    print(text, end="")
    return 0


def cmd_fetch_base(args):
    """Download the newest `emulator-runs-*` artifact of a branch (GitHub Actions)."""
    import io
    import urllib.error
    import urllib.request
    import zipfile

    token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
    repo = args.repo or os.environ.get("GITHUB_REPOSITORY")
    api = os.environ.get("GITHUB_API_URL", "https://api.github.com")
    if not token or not repo:
        raise SystemExit("fetch-base needs GITHUB_TOKEN and --repo (or GITHUB_REPOSITORY)")

    class NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, *a, **k):
            return None

    def get(url, auth=True, follow=True):
        req = urllib.request.Request(url, headers={"Accept": "application/vnd.github+json",
                                                   "X-GitHub-Api-Version": "2022-11-28"})
        if auth:
            req.add_header("Authorization", f"Bearer {token}")
        opener = urllib.request.build_opener() if follow else urllib.request.build_opener(NoRedirect)
        return opener.open(req, timeout=60)

    runs = json.load(get(f"{api}/repos/{repo}/actions/workflows/{args.workflow}/runs?branch={args.branch}"
                         f"&event={args.event}&per_page=20"))["workflow_runs"]
    for run in runs:
        if run.get("status") != "completed":
            continue
        artifacts = json.load(get(f"{api}/repos/{repo}/actions/runs/{run['id']}/artifacts?per_page=100"))["artifacts"]
        found = [a for a in artifacts if a["name"].startswith("emulator-runs-") and not a.get("expired")]
        if not found:
            continue
        # The download answers with a redirect to storage, which must not see the token.
        try:
            data = get(found[0]["archive_download_url"], follow=False).read()
        except urllib.error.HTTPError as e:
            if e.code not in (301, 302, 303, 307, 308):
                raise
            data = get(e.headers["Location"], auth=False).read()
        os.makedirs(args.out, exist_ok=True)
        with zipfile.ZipFile(io.BytesIO(data)) as z:
            for name in z.namelist():
                base = os.path.basename(name)
                if base == "index.json" or (base.endswith(".gz") and runfile.is_run_file(base)):
                    with open(os.path.join(args.out, base), "wb") as f:
                        f.write(z.read(name))
        print(f"{found[0]['name']} from run {run['id']} ({run['head_sha'][:7]}) -> {args.out}")
        return 0
    print(f"no emulator-runs artifact on {args.branch} yet")
    return 0


def cmd_index(args):
    index = runfile.write_index(args.folder)
    if not index:
        raise SystemExit(f"no run files in {args.folder}")
    print(f"{args.folder}/index.json: {[r['id'] for r in index['runs']]}")
    return 0


def cmd_serve(args):
    import serve
    return serve.main(args, sys.modules[__name__])


def cmd_client(args):
    import serve
    return serve.client_main(args)


def _terminate(*_):
    raise KeyboardInterrupt


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    def build_opts(sp):
        sp.add_argument("--ref", help="branch, tag or commit to run (built first if it is not there)")
        sp.add_argument("--build", help="a build folder (as `build` prints) instead of --ref")
        sp.add_argument("--env", default="staging", help="PlatformIO environment (default staging)")
        sp.add_argument("--jobs", type=int, default=2)

    def run_opts(sp):
        sp.add_argument("--tasks", action="store_true",
                        help="also record every allocation by owning task (about a third more time)")
        sp.add_argument("--no-stacks", action="store_true", help="world only: no task list, stacks or heap walk")
        sp.add_argument("--no-icount", action="store_true",
                        help="run on QEMU's wall clock instead of the instruction-counted clock. For experiments "
                             "only: the firmware's clock then outruns its processor (README, \"Speed\")")
        sp.add_argument("--seed", type=int, default=1, help="seed of the emulated random number generator")
        sp.add_argument("--gdb-port", type=int, help="GDB port between QEMU and the driver (default: a free one)")
        sp.add_argument("--first-start", action="store_true", help="boot the unprimed image: the first start of a new image")

    sp = sub.add_parser("doctor", help="show which tools are installed")
    sp.set_defaults(fn=cmd_doctor)

    sp = sub.add_parser("build", help="build a commit and make its flash image")
    sp.add_argument("--ref", default="HEAD")
    sp.add_argument("--env", default="staging")
    sp.add_argument("--jobs", type=int, default=2)
    sp.add_argument("--source", help="build this checkout in place instead of a worktree of --ref")
    sp.add_argument("--ref-name", help="the branch name to record (default: --ref)")
    sp.add_argument("--force", action="store_true", help="build again even if this commit was built")
    sp.add_argument("--no-prime", action="store_true", help="skip the priming boot")
    sp.add_argument("--elf", help="register an existing firmware.elf (with --flash and --sha) instead of building")
    sp.add_argument("--flash")
    sp.add_argument("--primed", help="an already primed flash image to register with --elf")
    sp.add_argument("--sha")
    sp.set_defaults(fn=cmd_build)

    sp = sub.add_parser("run", help="play a scenario and write a run file")
    build_opts(sp)
    run_opts(sp)
    sp.add_argument("--scenario", required=True, help="a built-in id or a *.scenario.json file")
    sp.add_argument("--out", required=True, help="folder for <scenario>.radrun.json and index.json")
    sp.add_argument("--gzip", action="store_true", help="write <scenario>.radrun.json.gz")
    sp.add_argument("--raw", help="folder for the raw records and logs (default: under the emulator home)")
    sp.add_argument("--firmware-ms", type=int, help="override the scenario's firmware time limit")
    sp.add_argument("--wall-s", type=int, help="override the scenario's wall time limit")
    sp.set_defaults(fn=cmd_run)

    sp = sub.add_parser("pack", help="pack a raw run folder into a run file")
    sp.add_argument("raw")
    sp.add_argument("out")
    sp.add_argument("--build")
    sp.add_argument("--sha")
    sp.add_argument("--elf", help="the ELF, to name call sites in a folder without symbols.json")
    sp.add_argument("--scenario")
    sp.add_argument("--mode", default="recorded")
    sp.add_argument("--finished", action="store_true", help="for folders without result.json: the scenario reached its end")
    sp.add_argument("--first-start", action="store_true", help="the folder was recorded from the unprimed image")
    sp.set_defaults(fn=cmd_pack)

    sp = sub.add_parser("check", help="schema, verdict and secret scan of run files")
    sp.add_argument("paths", nargs="+")
    sp.add_argument("--firmware-dir", action="append",
                    help="also scan for the credentials of this checkout's (or firmware folder's) platformio.ini; "
                         "this repository's own are always scanned for (repeatable)")
    sp.add_argument("--strict", action="store_true", help="also fail on a verdict other than pass")
    sp.set_defaults(fn=cmd_check)

    sp = sub.add_parser("compare", help="summary deltas of two run files as a Markdown table")
    sp.add_argument("a")
    sp.add_argument("b")
    sp.add_argument("--name-a", default="A")
    sp.add_argument("--name-b", default="B")
    sp.add_argument("--out")
    sp.set_defaults(fn=cmd_compare)

    sp = sub.add_parser("summary", help="Markdown table of a folder of runs")
    sp.add_argument("folder")
    sp.add_argument("--base", help="a folder of the base branch's runs to show differences from")
    sp.add_argument("--title", default="Emulator runs")
    sp.add_argument("--out", help="append the table to this file (for example $GITHUB_STEP_SUMMARY)")
    sp.set_defaults(fn=cmd_summary)

    sp = sub.add_parser("index", help="rewrite index.json from the run files in a folder")
    sp.add_argument("folder")
    sp.set_defaults(fn=cmd_index)

    sp = sub.add_parser("fetch-base", help="download a branch's newest emulator-runs artifact")
    sp.add_argument("--branch", required=True)
    sp.add_argument("--out", required=True)
    sp.add_argument("--repo", help="owner/name (default: GITHUB_REPOSITORY)")
    sp.add_argument("--event", default="push")
    sp.add_argument("--workflow", default="emulator-runs.yml")
    sp.set_defaults(fn=cmd_fetch_base)

    sp = sub.add_parser("serve", help="live mode: run the firmware and take input over WebSocket")
    build_opts(sp)
    run_opts(sp)
    sp.add_argument("--host", default="127.0.0.1")
    sp.add_argument("--port", type=int, default=8765)
    sp.add_argument("--scenario", help="play this scenario first; live input works throughout")
    sp.add_argument("--out", help="folder for saved sessions (default: under the emulator home)")
    sp.add_argument("--wall-s", type=int, default=3600, help="end a session after this long")
    sp.add_argument("--once", action="store_true", help="exit after the first session ends")
    sp.add_argument("--wait-client", action="store_true", help="boot only when the first client connects")
    sp.add_argument("--token", help="clients must connect with ?token=<this>")
    sp.add_argument("--origin", action="append", help="accept browser clients from this Origin only (repeatable)")
    sp.set_defaults(fn=cmd_serve)

    sp = sub.add_parser("client", help="a test client for live mode")
    sp.add_argument("url", nargs="?", default="ws://127.0.0.1:8765/live")
    sp.add_argument("--script", help='inputs as JSON: [[seconds, {"type": "input", ...}], ...]')
    sp.add_argument("--demo", action="store_true", help="wait for the menu, start Stroke Engine, turn the knob, stop")
    sp.add_argument("--seconds", type=float, default=120, help="disconnect after this long")
    sp.add_argument("--save", help="ask for the session at the end and write the run file here")
    sp.add_argument("--quiet", action="store_true")
    sp.set_defaults(fn=cmd_client)

    args = p.parse_args(argv)
    # A container or a CI runner stops a process with SIGTERM: end like Ctrl-C, so that a run
    # in progress stops its QEMU and GDB instead of leaving them behind.
    signal.signal(signal.SIGTERM, _terminate)
    try:
        return args.fn(args) or 0
    except KeyboardInterrupt:
        print("interrupted", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
