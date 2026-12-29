"""A small physical world around the OSSM firmware under QEMU, kept in GDB.

Nothing in the firmware image changes. Breakpoints stand in for hardware that
QEMU does not model:

- Stepper output: FastAccelStepper's MCPWM/PCNT driver is replaced by a model
  of its interrupt. Queue entries are consumed by virtual time (16 MHz ticks,
  read at the 1 kHz FreeRTOS tick) and their step pulses move a carriage on a
  rail with two hard stops. Direction comes from each entry's DIR pin level,
  as it does for the real servo drive.
- Current sensor (ADC1 channel 0, GPIO36): idle level plus a rise while the
  carriage is pushed into a stop, which is what sensorless homing looks for.
- Motor supply (ADC1 channel 3, GPIO39): a steady 24 V.
- Speed knob (ADC1 channel 6, GPIO34), encoder position and the encoder
  button (GPIO35): driven by a scenario file or by live input.
- Screen: the 1024-byte copy of what the OLED shows (display.cpp `shown`) is
  read after every flushDisplay().

Everything observed goes to world.jsonl in the output directory, one JSON
object per line with `k` (kind) and `t` (FreeRTOS tick, ms):

  m  motion        {x: mm, cur: % of ADC full scale, knob: %}
  f  OLED frame    {b: base64 of the 1024-byte page}
  s  settings      {speed, stroke, sensation, depth}        on change, 4 Hz
  r  free RAM      {free: bytes of internal 8-bit heaps}    4 Hz
  n  encoder       {pos: counts turned since the start}
  b  button        {v: 0 or 1}
  e  event         {msg, ...}     milestones, scenario labels, world events
  c  chapter       {name}         a named point for the viewer's chapter bar
  h  health tick   {}             the firmware printed a RAD_HEALTH line
  v  speed         {wall: s, speed: firmware ms per wall second}   1 per wall s
"""
import base64
import json
import os
import struct
import time

import gdb

from stubs import EarlyReturn, find_returns

TICKS_PER_MS = 16000          # FastAccelStepper TICKS_PER_S / 1000
QUEUE_LEN = 32
STEPS_PER_MM = 20.0           # 800 steps/rev, 20-tooth GT2 pulley
RAIL_MM = 181.0               # travel between the hard stops (rig: -156557..-8347 counts)
START_MM = 70.0               # where the carriage rests at power-on
MAX_TRAVEL = int(RAIL_MM * STEPS_PER_MM)

ADC_FULL = 4096
CURRENT_IDLE_RAW = 160        # ~3.9 %: zeroCurrent() takes this as the offset
CURRENT_MOVE_RAW = 20         # +0.5 % while stepping freely
STOP_PERCENT = 12.2           # more while driven into a stop (homing's limit is 6), unless the scenario says otherwise
PRESS_HOLD_MS = 40
SUPPLY_RAW = 568              # 24 V through the board's 1:40 divider: 600 mV with the ESP32's default calibration

BUTTON_PIN = 35

REPLACED = {"StepperQueue::startQueue_mcpwm_pcnt", "StepperQueue::forceStop_mcpwm_pcnt",
            "StepperQueue::_getPerformedPulses_mcpwm_pcnt", "adc1_get_raw"}


def addr_of(expr):
    return int(gdb.parse_and_eval(f"(long)&{expr}")) & 0xFFFFFFFF


def reg(name):
    return int(gdb.parse_and_eval(f"${name}")) & 0xFFFFFFFF


def field_offset(type_name, field, default):
    """Byte offset of a struct member, read from the ELF's debug info."""
    try:
        t = gdb.lookup_type(type_name).strip_typedefs()
        return t[field].bitpos // 8
    except (gdb.error, KeyError):
        return default


HOOKS = []


class Hook(gdb.Breakpoint):
    """Run fn at an address; fn may return an early-return value."""

    def __init__(self, addr, fn, ret_addr=None, name=None):
        self.fn = fn
        self.ret_addr = ret_addr
        self.name = name or getattr(fn, "__name__", "hook")
        self.hits = 0
        HOOKS.append(self)
        super().__init__(f"*{addr:#x}", internal=True)

    def stop(self):
        self.hits += 1
        W.beat()
        try:
            result = self.fn()
        except Exception as e:  # keep the target running
            print(f"[world] hook error at {self.location}: {e!r}", flush=True)
            result = None
        if self.ret_addr is not None and result is not None:
            if result is not True:
                gdb.execute(f"set $a2 = {int(result)}")
            gdb.execute(f"set $pc = {self.ret_addr:#x}")
        return W.ended or W.unplug_now


def connect(port):
    for attempt in range(40):                     # QEMU may still be opening its GDB port
        try:
            gdb.execute(f"target remote 127.0.0.1:{port}")
            return
        except gdb.error:
            if attempt == 39:
                raise
            time.sleep(0.5)


def power_cycle(out_dir, port):
    """Have emulator.py end this QEMU and start a new one from the same flash;
    then go on with that one. The breakpoints stay."""
    asked = f"{out_dir}/power-cut"
    with open(asked, "w"):
        pass
    give_up = time.time() + 60
    while os.path.exists(asked):
        if time.time() > give_up:
            raise gdb.error("no new QEMU after the power cut or the crash")
        time.sleep(0.2)
    try:
        gdb.execute("disconnect")
    except gdb.error:                             # the old QEMU is gone already
        pass
    connect(port)


class World:
    def __init__(self, out_dir, script, end_tick, wall_s=0, sink=None):
        self.inf = gdb.selected_inferior()
        self.tick_addr = addr_of("'tasks.c'::xTickCount")
        self.out = open(f"{out_dir}/world.jsonl", "w")
        self.script = script
        self.sink = sink              # live mode: every record also goes here
        self.end_tick = end_tick
        self.wall_start = time.time()
        self.wall_deadline = self.wall_start + wall_s if wall_s else None
        self.ended = False
        self.outcome = None           # why the run ended
        self.last_now = 0
        self.restarts = 0
        self.crashes = 0              # crashes the scenario asked for
        self.crash_now = False
        self.restart_now = False      # its panic handler is done (driver.py)
        self.power_cuts = 0           # and power cuts
        self.unplug_now = False
        self.heartbeat, self.beat_at = f"{out_dir}/heartbeat", 0
        self.tick_base = 0            # firmware ms before the last restart
        self.last_raw_tick = 0
        self.on_restart = []          # called when the firmware starts again
        # stepper queue layout
        self.q_read = field_offset("StepperQueueBase", "read_idx", 192)
        self.q_running = field_offset("StepperQueue", "_isRunning", 213)
        # carriage
        self.phys = int(START_MM * STEPS_PER_MM)
        self.target = self.phys   # the servo's: it keeps one behind a stop, and presses until that comes back
        percent = script.sc.get("machine", {}).get("stop_percent", STOP_PERCENT)
        self.press_raw = round(percent * ADC_FULL / 100)
        self.queues = {}          # queue address -> entry start (ms, float)
        self.last_step_ms = -1e9
        self.last_press_ms = -1e9
        self.press_started = None
        self.contacts = []
        self.last_motion_t = -1
        self.last_motion = None
        self.steps_total = 0
        # inputs
        self.knob_pct = 0.0
        self.button = 0
        self.enc_total = 0
        self.enc_addr = addr_of("encoder.encoder0Pos")
        self.menu_addr = addr_of("menuState")
        self.digital_bp = None
        self.rng = 12345
        # screen
        self.shown_addr = addr_of("'(anonymous namespace)::shown'")
        self.last_frame = None
        # memory
        self.heaps = []
        self.heaps_at = -1e9
        self.last_ram_t = -1e9
        self.settings_addr = addr_of("settings")
        self.last_settings = None
        self.radio = None         # Wi-Fi (fake_router.py), in a scenario with routers
        # speed
        self.speed_wall = self.wall_start
        self.speed_tick = 0

    # -- plumbing ---------------------------------------------------------
    def tick(self):
        """Firmware ms since the run began. A restart the scenario asked for
        starts the firmware's own count again; the run's goes on."""
        raw = struct.unpack("<I", bytes(self.inf.read_memory(self.tick_addr, 4)))[0]
        if raw + 1000 < self.last_raw_tick and self.restarts < self.crashes + self.power_cuts:
            self.firmware_restarted()
        self.last_raw_tick = raw
        return self.tick_base + raw

    def firmware_restarted(self):
        self.tick_base += self.last_raw_tick
        self.restarts += 1
        self.queues.clear()
        self.press_started = None
        self.last_frame = None
        self.heaps, self.heaps_at = [], -1e9
        print(f"[world] firmware restarted at {self.tick_base} ms, as the scenario asked", flush=True)
        self.emit("e", self.tick_base, msg="firmware restarted", x=round(self.phys / STEPS_PER_MM, 2))
        for fn in self.on_restart:
            fn()

    def crash(self):
        """The task that feeds the stepper calls abort() next: the firmware's
        own panic handler runs. Then the driver starts the machine again from
        the flash as it is, and the firmware is told that it crashed."""
        self.crashes += 1
        self.crash_now = True
        self.event("crash", x=round(self.phys / STEPS_PER_MM, 2),
                   moving=self.tick() - self.last_step_ms < 10)

    def unplug(self):
        """A power cut: the driver stops here and starts the machine again from
        the flash as it is (power_cycle)."""
        self.power_cuts += 1
        self.unplug_now = True
        self.event("power cut", x=round(self.phys / STEPS_PER_MM, 2),
                   moving=self.tick() - self.last_step_ms < 10)

    def beat(self):
        """Tells emulator.py that the firmware still runs."""
        wall = time.time()
        if wall - self.beat_at >= 5:
            self.beat_at = wall
            with open(self.heartbeat, "w"):
                pass

    def rd(self, addr, n):
        return bytes(self.inf.read_memory(addr, n))

    def wr(self, addr, data):
        self.inf.write_memory(addr, data)

    def emit(self, kind, t, **kw):
        kw["k"] = kind
        kw["t"] = t
        self.out.write(json.dumps(kw, separators=(",", ":")) + "\n")
        if self.sink is not None:
            self.sink(kw)

    def event(self, msg, **kw):
        t = self.tick()
        print(f"[world] {t / 1000:8.3f}s {msg}", flush=True)
        self.emit("e", t, msg=msg, **kw)

    def chapter(self, name):
        self.emit("c", self.tick(), name=name)

    def end(self, outcome):
        if not self.ended:
            self.ended = True
            self.outcome = outcome

    def noise(self, span):
        self.rng = (self.rng * 1103515245 + 12345) & 0x7FFFFFFF
        return (self.rng >> 8) % (2 * span + 1) - span

    # -- inputs (a scenario or a live client calls these) --------------------
    def set_knob(self, pct):
        self.knob_pct = min(max(float(pct), 0.0), 100.0)

    def turn_encoder(self, delta):
        pos = struct.unpack("<i", self.rd(self.enc_addr, 4))[0]
        self.wr(self.enc_addr, struct.pack("<i", pos + int(delta)))
        self.enc_total += int(delta)
        self.emit("n", self.tick(), pos=self.enc_total)

    def set_button(self, level):
        self.button = 1 if level else 0
        self.emit("b", self.tick(), v=self.button)

    def arm_button(self, on):
        """The GPIO read hook costs a breakpoint per read of any pin, so it is
        only armed around a press."""
        if self.digital_bp is not None:
            self.digital_bp.enabled = bool(on)

    def menu_option(self):
        return self.rd(self.menu_addr, 1)[0]

    def homing_failure_reason(self):
        """At the entry of failHoming(reason): its text."""
        try:
            return gdb.parse_and_eval("(const char *)$a3").string()
        except (gdb.error, UnicodeDecodeError):
            return None

    # -- stepper ISR model ---------------------------------------------------
    def entry(self, q, idx):
        b = self.rd(q + 6 * (idx & (QUEUE_LEN - 1)), 6)
        steps, flags, ticks = b[0], b[1], struct.unpack_from("<H", b, 2)[0]
        return steps, (flags >> 4) & 1, ticks

    def duration_ms(self, steps, ticks):
        return max(steps, 1) * ticks / TICKS_PER_MS

    def move(self, n, dir_high, now):
        """n step pulses with the DIR pin high or low."""
        if n <= 0:
            return
        self.steps_total += n
        self.target += n if dir_high else -n
        self.phys = min(max(self.target, 0), MAX_TRAVEL)
        self.last_step_ms = now
        if self.phys != self.target:
            if self.press_started is None:
                self.press_started = now
                self.event("carriage reached a hard stop",
                           stop="high" if self.target > MAX_TRAVEL else "low")
            self.last_press_ms = now

    def advance(self, q, now):
        """Consume finished queue entries, as the PCNT interrupt would."""
        if q not in self.queues:
            return
        mem = self.rd(q + self.q_read, 2)
        rp, wp = mem[0], mem[1]
        start = self.queues[q]
        changed = False
        while rp != wp:
            steps, dir_high, ticks = self.entry(q, rp)
            dur = self.duration_ms(steps, ticks)
            if start + dur > now:
                break
            self.move(steps, dir_high, now)
            start += dur
            rp = (rp + 1) & 0xFF
            changed = True
        self.queues[q] = start
        if changed:
            self.wr(q + self.q_read, bytes([rp]))
        if rp == wp and self.rd(q + self.q_running, 1)[0]:
            self.wr(q + self.q_running, b"\0")   # init_stop(): ran out of commands
            self.queues[q] = now

    def done_pulses(self, q, now):
        mem = self.rd(q + self.q_read, 2)
        if mem[0] == mem[1] or q not in self.queues:
            return 0
        steps, _, ticks = self.entry(q, mem[0])
        if steps == 0 or ticks == 0:
            return 0
        return min(steps, int((now - self.queues[q]) * TICKS_PER_MS / ticks))

    def on_start_queue(self):
        q = reg("a2")
        now = self.tick()
        self.queues[q] = float(now)
        self.wr(q + self.q_running, b"\1\0")    # _isRunning, _nextCommandIsPrepared
        return True

    def on_force_stop(self):
        q = reg("a2")
        now = self.tick()
        self.advance(q, now)
        mem = self.rd(q + self.q_read, 2)
        if mem[0] != mem[1] and q in self.queues:
            steps, dir_high, _ = self.entry(q, mem[0])
            self.move(self.done_pulses(q, now), dir_high, now)
        self.wr(q + self.q_running, b"\0")
        self.wr(q + self.q_read, bytes([mem[1]]))
        self.queues[q] = float(now)
        return True

    def on_performed_pulses(self):
        return self.done_pulses(reg("a2"), self.tick())

    def on_manage(self):
        now = self.tick()
        if now + 1000 < self.last_now:
            # The tick went back: the firmware restarted. The timeline cannot
            # continue, so the run ends here.
            self.restarts += 1
            self.emit("e", self.last_now, msg="firmware restarted", tick_after=now)
            print(f"[world] firmware restarted at {self.last_now} ms", flush=True)
            self.end("firmware restarted")
            return None
        self.last_now = now
        for q in list(self.queues):
            self.advance(q, now)
        if self.phys != self.target:
            self.last_press_ms = now
        if self.press_started is not None and now - self.last_press_ms > PRESS_HOLD_MS:
            ms = self.last_press_ms - self.press_started + 1
            self.contacts.append(ms)
            self.event(f"left the hard stop after {ms} ms of contact", contact_ms=ms)
            self.press_started = None
        self.sample(now)
        self.script.step(self, now)
        if self.radio is not None:
            self.radio.step(now)
        if self.end_tick and now >= self.end_tick:
            self.end("firmware time limit")
        wall = time.time()
        if self.wall_deadline and wall > self.wall_deadline:
            self.end("wall time limit")
        if self.crash_now:
            self.crash_now = False
            gdb.execute(f"set $pc = {addr_of('abort'):#x}")
            return None
        if wall - self.speed_wall >= 1.0:
            self.emit("v", now, wall=round(wall - self.wall_start, 1),
                      speed=round((now - self.speed_tick) / (wall - self.speed_wall)))
            self.speed_wall, self.speed_tick = wall, now
        return None

    # -- sensors -------------------------------------------------------------
    def current_raw(self, now):
        raw = CURRENT_IDLE_RAW + self.noise(6)
        if now - self.last_step_ms < 10:
            raw += CURRENT_MOVE_RAW
        if now - self.last_press_ms < PRESS_HOLD_MS:
            raw += self.press_raw
        return raw

    def on_adc(self):
        ch = reg("a2")
        if ch == 0:
            return self.current_raw(self.tick())
        if ch == 3:
            return SUPPLY_RAW
        if ch == 6:
            return int(self.knob_pct * ADC_FULL / 100.0)
        return 0

    def on_digital_read(self):
        if reg("a2") == BUTTON_PIN:
            return self.button
        return None

    # -- recording -----------------------------------------------------------
    def sample(self, now):
        moving = now - self.last_step_ms < 10
        state = (self.phys, moving)
        if now - self.last_motion_t >= (10 if moving else 200) and (
                state != self.last_motion or now - self.last_motion_t >= 1000):
            self.emit("m", now, x=round(self.phys / STEPS_PER_MM, 2),
                      cur=round(self.current_raw(now) * 100 / ADC_FULL, 1),
                      knob=round(self.knob_pct, 1))
            self.last_motion_t, self.last_motion = now, state
        if now - self.last_ram_t >= 250:
            self.last_ram_t = now
            self.sample_ram(now)
            self.sample_settings(now)

    def sample_ram(self, now):
        if now - self.heaps_at > 5000:
            self.heaps_at = now
            heaps = []
            node = gdb.parse_and_eval("registered_heaps")["slh_first"]
            while int(node) != 0:
                h = node.dereference()
                caps = [int(h["caps"][i]) for i in range(3)]
                u = caps[0] | caps[1] | caps[2]
                if u & 0x800 and u & 0x4:
                    heaps.append(int(h["heap"]))
                node = h["next"]["sle_next"]
            self.heaps = heaps
        free = low = 0
        for handle in self.heaps:
            # struct multi_heap_info: lock, free_bytes, minimum_free_bytes, ...
            info = gdb.Value(handle).cast(gdb.lookup_type("struct multi_heap_info").pointer())
            free += int(info["free_bytes"])
            low += int(info["minimum_free_bytes"])
        # `low` is the heaps' own low-water mark (what heap_caps_get_minimum_free_size returns):
        # a dip between two samples is in it, which the 4 Hz `free` values can miss.
        self.emit("r", now, free=free, low=low)

    def sample_settings(self, now):
        raw = self.rd(self.settings_addr, 20)
        speed, stroke, sensation, depth, _ = struct.unpack("<5f", raw)
        cur = (round(speed, 1), round(stroke, 1), round(sensation, 1), round(depth, 1))
        if cur != self.last_settings:
            self.last_settings = cur
            self.emit("s", now, speed=cur[0], stroke=cur[1], sensation=cur[2], depth=cur[3])

    def on_flush_done(self):
        frame = self.rd(self.shown_addr, 1024)
        if frame != self.last_frame:
            self.last_frame = frame
            self.emit("f", self.tick(), b=base64.b64encode(frame).decode())
        return None


W = None


def install(out_dir, script, end_tick, stub_specs, wall_s=0, sink=None):
    """stub_specs: the plain early-return stubs, [(function, return value or None)].

    Returns the world, the stubs and the milestone labels that could not be
    placed (their function is not in this build).
    """
    global W
    W = World(out_dir, script, end_tick, wall_s, sink)
    # Code patches would be cheaper than breakpoints, but QEMU ignores debugger
    # writes to flash-mapped code, so constant stubs stay breakpoints.
    stubs = [EarlyReturn(s, r) for s, r in stub_specs if s not in REPLACED]

    def returning(spec, fn):
        start, rets = find_returns(spec)
        return Hook(start + 3, fn, ret_addr=rets[-1])

    returning("StepperQueue::startQueue_mcpwm_pcnt", W.on_start_queue)
    returning("StepperQueue::forceStop_mcpwm_pcnt", W.on_force_stop)
    returning("StepperQueue::_getPerformedPulses_mcpwm_pcnt", W.on_performed_pulses)
    returning("adc1_get_raw", W.on_adc)
    W.digital_bp = returning("__digitalRead", W.on_digital_read)
    W.digital_bp.enabled = False
    Hook(find_returns("FastAccelStepperEngine::manageSteppers")[0] + 3, W.on_manage)
    _, rets = find_returns("flushDisplay")
    for r in rets:
        Hook(r, W.on_flush_done)
    missing = []
    for spec, label in script.milestones:
        try:
            addr = addr_of(spec)
        except gdb.error:
            missing.append(label)
            continue
        Hook(addr + 3, (lambda lab: lambda: script.milestone(W, lab))(label), name=f"milestone {label}")
    return W, stubs, missing
