"""gdb -batch -x driver.py: boot the OSSM in QEMU inside the modelled world.

Started by ossm_emu.py, which launches QEMU halted with a GDB port and passes
a JSON configuration file in OSSM_EMU_CONFIG:

  elf, flash, out_dir, gdb_port, stubs [[function, return value or null]],
  scenario (a rad-scenario/1 object or null), end_tick (firmware ms, 0 = no
  limit), wall_s, recorder {"stacks": bool, "heap": bool},
  live {"host", "port"} or null

Writes world.jsonl (and tasks.jsonl, symbols.json) into out_dir and, at the
end, result.json with how the run ended.
"""
import json
import os
import sys
import time

import gdb

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fake_hci    # noqa: E402
import scenario    # noqa: E402
import world       # noqa: E402
from stubs import EarlyReturn    # noqa: E402

CFG = json.load(open(os.environ["OSSM_EMU_CONFIG"]))
OUT = CFG["out_dir"]


def log(msg):
    print(f"[gdb] {msg}", flush=True)


gdb.execute("set pagination off")
gdb.execute("set confirm off")
gdb.execute("set trust-readonly-sections on")     # flash code is not mapped at reset
gdb.execute(f"file {CFG['elf']}")
gdb.execute("set breakpoint always-inserted on")  # otherwise breakpoints are missed on the second core
world.connect(CFG["gdb_port"])

# For looking into the tooling itself: extra GDB commands, e.g. OSSM_EMU_GDB_EXTRA="set debug remote 1"
# writes every packet between GDB and QEMU to gdb.log.
for command in filter(None, (c.strip() for c in os.environ.get("OSSM_EMU_GDB_EXTRA", "").split(";"))):
    gdb.execute(command)

bridge = None
if CFG.get("live"):
    import live
    bridge = live.Bridge(CFG["live"]["host"], CFG["live"]["port"])

player = scenario.Player(CFG.get("scenario"), live=bridge)
W, stubs, missing = world.install(OUT, player, int(CFG.get("end_tick") or 0),
                                  [(s, r) for s, r in CFG["stubs"]], float(CFG.get("wall_s") or 0),
                                  sink=bridge.sink if bridge else None)
if missing:
    log(f"milestones not in this build: {missing}")
fake_hci.install()
if player.sc.get("routers"):
    import fake_router
    fake_router.install(player.sc["routers"], CFG["flash"])
REC = None
recorder = CFG.get("recorder") or {}
if recorder.get("stacks") or recorder.get("heap"):
    import taskrec
    REC = taskrec.install(OUT, heap=bool(recorder.get("heap")))

panic = {"hit": False, "bt": [], "count": 0}


class Panic(gdb.Breakpoint):
    def stop(self):
        panic["count"] += 1
        if panic["count"] <= W.crashes:
            log("panic handler reached, as the scenario asked")
            return False
        log("panic handler reached")
        panic["hit"] = True
        try:
            f = gdb.newest_frame()
            while f is not None and len(panic["bt"]) < 12:
                panic["bt"].append(f.name() or hex(f.pc()))
                f = f.older()
        except gdb.error:
            pass
        log("panic backtrace: " + " <- ".join(panic["bt"]))
        W.end("firmware panic")
        return True


class CrashRestart(gdb.Breakpoint):
    """The panic handler is done and restarts the processor. QEMU does not get
    through that: ESP-IDF's own start-up hangs in the timer interrupt. So after
    a crash the scenario asked for, a new QEMU starts from the flash this one
    leaves. The firmware would take that for a power-on, therefore
    esp_reset_reason() answers ESP_RST_PANIC from then on, as it does on the
    chip after a crash."""

    ESP_RST_PANIC = 4

    def __init__(self):
        self.reason = EarlyReturn("esp_reset_reason", self.ESP_RST_PANIC, log=log)
        self.reason.enabled = False
        super().__init__("panic_restart", internal=True)

    def stop(self):
        if panic["count"] > W.crashes:
            return False
        W.restart_now = True
        return True


crash_restart = None
try:
    Panic("esp_panic_handler", internal=True)
    crash_restart = CrashRestart()
except gdb.error as e:
    log(f"no breakpoints for a panic and the restart after it: {e}")



def note_stall():
    """The firmware hangs and emulator.py stopped it: where each processor stands."""
    with open(f"{OUT}/stall.txt", "a") as f:
        for command in ("info threads", "thread apply all -c -- backtrace 16", "thread apply all -c -- x/6i $pc",
                        "print s_cpu_up", "print s_cpu_inited", "print s_resume_cores", "print s_system_inited",
                        "print s_system_full_inited", "print port_xSchedulerRunning"):
            try:
                f.write(f"(gdb) {command}\n{gdb.execute(command, to_string=True)}\n")
            except gdb.error as e:
                f.write(f"(gdb) {command}\n{e}\n")


t0 = time.time()
lost = None
try:
    gdb.execute("continue")
    while (W.unplug_now or W.restart_now) and not W.ended:
        log("a new start after the crash" if W.restart_now else "the scenario cuts the power")
        if crash_restart:
            crash_restart.reason.enabled = W.restart_now
        W.unplug_now = W.restart_now = False
        world.power_cycle(OUT, CFG["gdb_port"])
        gdb.execute("continue")
except (gdb.error, KeyboardInterrupt) as e:
    lost = str(e) or "interrupted"
    log(f"continue ended: {lost}")
if not W.ended and not panic["hit"] and gdb.selected_thread() is not None:
    W.outcome = "the firmware hung"
    note_stall()

try:
    tick = W.tick()
except gdb.error:
    tick = W.last_now
if lost and not W.outcome:
    W.outcome = "the emulator stopped"
result = {
    "outcome": W.outcome or "stopped",
    "finished": player.finished,
    "phase": player.phase(),
    "panic": panic["hit"],
    "panic_bt": panic["bt"],
    "restarts": W.restarts,
    "crashes": W.crashes,
    "power_cuts": W.power_cuts,
    "tick": tick,
    "wall_s": round(time.time() - t0, 1),
    "contacts_ms": W.contacts,
    "steps": W.steps_total,
    "carriage_mm": round(W.phys / world.STEPS_PER_MM, 1),
    "missing_milestones": missing,
    "hooks": {f"{b.name} {b.location}": b.hits for b in world.HOOKS},
    "stubs": {s.spec: s.hits for s in stubs},
}
W.emit("e", tick, msg="end of run", contacts_ms=W.contacts, steps=W.steps_total, outcome=result["outcome"])
W.out.close()
if REC:
    REC.out.close()
    with open(f"{OUT}/symbols.json", "w") as f:
        json.dump(REC.symbols(), f, separators=(",", ":"))
    result["task_records"] = REC.counts
    log(f"task records {REC.counts}, live tasks {len(REC.live)}")
with open(f"{OUT}/result.json", "w") as f:
    json.dump(result, f, indent=1)
if bridge:
    bridge.close(result["outcome"])
log(f"wall {result['wall_s']:.0f}s, virtual tick {tick}, {result['phase']}, outcome {result['outcome']}, "
    f"contacts {W.contacts}, carriage {result['carriage_mm']} mm")
for name, hits in list(result["stubs"].items()) + list(result["hooks"].items()):
    log(f"{name}: {hits} hits")
try:
    gdb.execute("kill")
except gdb.error:
    pass
