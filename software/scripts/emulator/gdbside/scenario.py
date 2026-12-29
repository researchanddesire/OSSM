"""Scenario engine: plays a `rad-scenario/1` file (or an older `ossm-scenario/1` one) against the world, and
applies live input. Pure Python (no gdb import), so it is unit-tested on the
host with a fake world (test_scenario.py).

A scenario is a list of steps played in order. Each step waits for a
milestone (a label the world reports when the firmware reaches a function),
then runs its timed actions. See README.md for the file format.
"""

# Firmware function -> the label reported when it is entered. A function that
# a build does not have is skipped; steps that wait for its label never fire.
DEFAULT_MILESTONES = [
    ("homing::startHoming", "homing pass 1"),
    ("homing::startSecondHoming", "homing pass 2"),
    ("'homing::(anonymous namespace)::failHoming'", "homing failed"),
    ("menu::drawMenu", "menu"),
    ("pages::drawPreflight", "preflight"),
    ("simple_penetration::startSimplePenetration", "simple penetration"),
    ("play_controls::drawPlayControls", "play controls"),
    ("pattern_controls::drawPatternControls", "pattern controls"),
    ("stroke_engine::startStrokeEngine", "stroke engine"),
    ("'(anonymous namespace)::emitHealth'", "_health"),
]

# Reported by fake_router.py in a scenario with `routers`: the OSSM is on a network, and a network that
# lets it in is in the flash.
JOINED, STORED = "network joined", "network stored"

SCHEMA = "rad-scenario/1"
SCHEMAS = (SCHEMA, "ossm-scenario/1")      # the older name is the same format
ARM_LEAD_MS = 150         # the GPIO hook is armed this long before a press
DISARM_LAG_MS = 600       # and disarmed this long after the release
RETRY_MS = 2500
RETRIES = 4
RETRY_HELD_MS = 150
RETRY_LABEL = "button pressed again: the click before was not registered"
PRESS_MS = 120            # live "press"
LONG_MS = 1300            # live "long"
PRESS_GAP_MS = 150        # between the presses of a double press
ACTION_KEYS = {"at", "label", "chapter", "encoder", "encoder_ramp", "knob", "knob_ramp", "press", "times",
               "gap_ms", "button", "end", "retry_until", "retry_ms", "retries", "crash", "unplug", "still", "save",
               "router"}
STEP_KEYS = {"after", "nth", "once", "label", "chapter", "timeout_ms", "do"}
MACHINE_KEYS = {"stop_percent"}


class ScenarioError(ValueError):
    pass


def validate(sc):
    """Raise ScenarioError for a file the engine would not play as written."""
    if not isinstance(sc, dict) or sc.get("schema") not in SCHEMAS:
        raise ScenarioError(f"schema must be {SCHEMA!r} (or the older {SCHEMAS[1]!r})")
    for key in ("id", "name"):
        if not isinstance(sc.get(key), str) or not sc[key]:
            raise ScenarioError(f"{key!r} must be a non-empty string")
    if not all(c.isalnum() or c in "-_" for c in sc["id"]):
        raise ScenarioError("'id' may hold letters, digits, '-' and '_' only")
    labels = {label for _, label in DEFAULT_MILESTONES}
    for m in sc.get("milestones", []):
        if not isinstance(m, dict) or not isinstance(m.get("symbol"), str) or not isinstance(m.get("label"), str):
            raise ScenarioError("each milestone needs a 'symbol' and a 'label'")
        labels.add(m["label"])
    routers = sc.get("routers", {})
    if not isinstance(routers, dict) or not all(name and isinstance(p, str) for name, p in routers.items()):
        raise ScenarioError("'routers' maps each network's name to its password")
    if routers:
        labels |= {JOINED, STORED}
    steps = sc.get("steps", [])
    if not isinstance(steps, list):
        raise ScenarioError("'steps' must be a list")
    for i, step in enumerate(steps):
        where = f"steps[{i}]"
        if not isinstance(step, dict) or step.get("after") not in labels:
            raise ScenarioError(f"{where}: 'after' must be one of {sorted(labels - {'_health'})}")
        unknown = set(step) - STEP_KEYS
        if unknown:
            raise ScenarioError(f"{where}: unknown keys {sorted(unknown)}")
        for j, act in enumerate(step.get("do", [])):
            here = f"{where}.do[{j}]"
            if not isinstance(act, dict) or not isinstance(act.get("at"), (int, float)) or act["at"] < 0:
                raise ScenarioError(f"{here}: 'at' (ms after the step began) is required")
            unknown = set(act) - ACTION_KEYS
            if unknown:
                raise ScenarioError(f"{here}: unknown keys {sorted(unknown)}")
            if "encoder_ramp" in act and not {"steps", "each", "every_ms"} <= set(act["encoder_ramp"]):
                raise ScenarioError(f"{here}: encoder_ramp needs steps, each and every_ms")
            if "knob_ramp" in act and not {"to", "ms"} <= set(act["knob_ramp"]):
                raise ScenarioError(f"{here}: knob_ramp needs to and ms")
            if "button" in act and act["button"] not in ("down", "up"):
                raise ScenarioError(f"{here}: button is 'down' or 'up'")
            if "retry_until" in act and ("press" not in act or act["retry_until"] not in labels):
                raise ScenarioError(f"{here}: retry_until goes with press and names a milestone")
            if ("times" in act or "gap_ms" in act) and "press" not in act:
                raise ScenarioError(f"{here}: times and gap_ms go with press")
            for key in ("crash", "unplug"):
                if key in act and act[key] is not True:
                    raise ScenarioError(f"{here}: {key} is true")
            if "still" in act and (isinstance(act["still"], bool) or not isinstance(act["still"], (int, float))
                                   or act["still"] <= 0):
                raise ScenarioError(f"{here}: still is the time in ms the rod has to rest")
            if act.get("times", 1) not in (1, 2, 3):
                raise ScenarioError(f"{here}: times is 1, 2 or 3")
            if "save" in act and not (routers and _two_texts(act["save"])):
                raise ScenarioError(f"{here}: save is [name, password], in a scenario with routers")
            if "router" in act and not (_two_texts(act["router"]) and act["router"][0] in routers
                                        and act["router"][1] in ("on", "off")):
                raise ScenarioError(f"{here}: router is [a name in routers, 'on' or 'off']")
    boot = sc.get("boot", {})
    if boot.get("stored_drawing") and not boot.get("primed", True):
        raise ScenarioError("boot.stored_drawing needs a normal start (boot.primed)")
    limits = sc.get("limits", {})
    for key in ("firmware_ms", "wall_s"):
        if key in limits and (not isinstance(limits[key], (int, float)) or limits[key] <= 0):
            raise ScenarioError(f"limits.{key} must be a positive number")
    machine = sc.get("machine", {})
    unknown = set(machine) - MACHINE_KEYS
    if unknown:
        raise ScenarioError(f"machine: unknown keys {sorted(unknown)}")
    percent = machine.get("stop_percent", 1)
    if not isinstance(percent, (int, float)) or not 0 < percent <= 50:
        raise ScenarioError("machine.stop_percent must be more than 0 and at most 50")
    return sc


def _two_texts(value):
    return isinstance(value, list) and len(value) == 2 and all(isinstance(v, str) for v in value)


def ramp(t, t0, t1, v0, v1):
    if t <= t0:
        return v0
    if t >= t1:
        return v1
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0)


class Player:
    """Drives the world: scenario steps, their timed actions and live input.

    The world calls milestone() when the firmware reaches a milestone function
    and step() about once per firmware millisecond that the stepper task runs.
    """

    def __init__(self, scenario=None, live=None):
        self.sc = scenario or {"steps": []}
        self.live = live                      # object with poll(player, world, now), or None
        self.milestones = list(DEFAULT_MILESTONES)
        for m in self.sc.get("milestones", []):
            self.milestones.append((m["symbol"], m["label"]))
        self.steps = self.sc.get("steps", [])
        self.cursor = 0                       # the step being waited for
        self.seen = 0                         # times its milestone came up since it was armed
        self.fired_at = None                  # when the last step fired
        self.timeout_ms = None                # of the last step fired
        self.actions = []                     # [due_ms, fn, label, chapter, keep]
        self.presses = 0                      # presses the GPIO hook is armed for
        self.knob = None                      # active ramp: (t0, t1, v0, v1)
        self.knob_nominal = 0.0               # where the last ramp was meant to end
        self.retry = None                     # {"until", "at", "left", "ms"}
        self.on_homing_failed = self.sc.get("on_homing_failed", "end")
        self.homing_failed_at = None
        self.rest = None                      # (until, step pulses so far): the rod has to rest
        self.finished = False                 # the scenario reached an "end" action

    # -- helpers ---------------------------------------------------------------
    def phase(self):
        if self.cursor == 0:
            return "boot"
        return f"step {self.cursor}/{len(self.steps)} ({self.steps[self.cursor - 1]['after']})"

    def _add(self, due, fn, label=None, chapter=None, keep=False):
        self.actions.append([due, fn, label, chapter, keep])

    def _listen(self, w, on):
        """Arm the GPIO hook for a press, or let go of it. Presses close together share it: it stays
        armed until the last one is over."""
        self.presses = max(0, self.presses + (1 if on else -1))
        w.arm_button(self.presses > 0)

    def press(self, w, at, held_ms, label=None, chapter=None, times=1, gap_ms=PRESS_GAP_MS):
        """Button down at `at` for held_ms, `times` in a row. The GPIO hook is armed around it."""
        self._add(at - ARM_LEAD_MS, lambda: self._listen(w, True), keep=True)
        for i in range(times):
            down = at + i * (held_ms + gap_ms)
            self._add(down, lambda: w.set_button(1), label if i == 0 else None, chapter if i == 0 else None)
            self._add(down + held_ms, lambda: w.set_button(0), "button released", keep=True)
        self._add(at + (times - 1) * (held_ms + gap_ms) + held_ms + DISARM_LAG_MS,
                  lambda: self._listen(w, False), keep=True)

    def _schedule(self, w, now, act):
        at = now + act["at"]
        label, chapter = act.get("label"), act.get("chapter")
        if "press" in act:
            times, gap = int(act.get("times", 1)), act.get("gap_ms", PRESS_GAP_MS)
            self.press(w, at, act["press"], label, chapter, times, gap)
            if "retry_until" in act:
                ms = act.get("retry_ms", RETRY_MS)
                # A single click is repeated a little longer; a double press as it was written.
                self.retry = {"until": act["retry_until"], "at": at + ms, "ms": ms,
                              "left": act.get("retries", RETRIES), "times": times, "gap": gap,
                              "held": RETRY_HELD_MS if times == 1 else act["press"]}
            return
        if "encoder_ramp" in act:
            r = act["encoder_ramp"]
            self._add(at, lambda: None, label, chapter)
            for i in range(int(r["steps"])):
                self._add(at + r["every_ms"] * i, (lambda d: lambda: w.turn_encoder(d))(r["each"]))
            return
        if "encoder" in act:
            fn = (lambda d: lambda: w.turn_encoder(d))(act["encoder"])
        elif "knob_ramp" in act:
            fn = (lambda r, t0: lambda: self._start_ramp(w, t0, r))(act["knob_ramp"], at)
        elif "knob" in act:
            fn = (lambda v: lambda: self._set_knob(w, v))(act["knob"])
        elif "button" in act:
            if act["button"] == "down":
                self._add(at - ARM_LEAD_MS, lambda: self._listen(w, True), keep=True)
                fn = lambda: w.set_button(1)
            else:
                self._add(at + DISARM_LAG_MS, lambda: self._listen(w, False), keep=True)
                fn = lambda: w.set_button(0)
        elif act.get("crash"):
            fn = lambda: w.crash()
        elif act.get("unplug"):
            fn = lambda: w.unplug()
        elif "still" in act:
            fn = lambda: self._watch_rest(w, act["still"])
        elif "save" in act:
            fn = lambda: w.radio.save(*act["save"])
        elif "router" in act:
            fn = lambda: w.radio.switch(act["router"][0], act["router"][1] == "on")
        elif act.get("end"):
            fn = lambda: self._finish(w)
        else:
            fn = lambda: None
        self._add(at, fn, label, chapter)

    def _set_knob(self, w, value):
        self.knob = None
        self.knob_nominal = float(value)
        w.set_knob(value)

    def _start_ramp(self, w, t0, r):
        v0 = float(r.get("from", self.knob_nominal))
        self.knob = (t0, t0 + r["ms"], v0, float(r["to"]))
        self.knob_nominal = float(r["to"])

    def _watch_rest(self, w, ms):
        self.rest = (w.tick() + ms, w.steps_total)

    def _finish(self, w):
        self.finished = True
        w.end("scenario finished")

    def _fire(self, w, now, step):
        """The awaited milestone arrived: start the step's actions. Releases
        and re-arming left over from the step before still happen."""
        self.actions = [a for a in self.actions if a[4]]
        self.retry = None
        self.fired_at = now
        self.timeout_ms = step.get("timeout_ms")
        self.cursor += 1
        self.seen = 0
        if step.get("label"):
            w.event(step["label"])
        if step.get("chapter"):
            w.chapter(step["chapter"])
        for act in step.get("do", []):
            self._schedule(w, now, act)
        self.actions.sort(key=lambda a: a[0])

    # -- called by the world ---------------------------------------------------
    def milestone(self, w, label):
        now = w.tick()
        if label == "_health":
            w.emit("h", now)
            return
        extra = {}
        if label == "homing failed":
            reason = getattr(w, "homing_failure_reason", lambda: None)()
            if reason:
                extra["reason"] = reason
        w.event(label, **extra)
        if self.retry and label == self.retry["until"]:
            self.retry = None
        if self.cursor < len(self.steps) and self.steps[self.cursor]["after"] == label:
            self.seen += 1
            if self.seen >= self.steps[self.cursor].get("nth", 1):
                self._fire(w, now, self.steps[self.cursor])
        elif label == "homing failed" and self.on_homing_failed == "end" and self.homing_failed_at is None:
            self.homing_failed_at = now

    def step(self, w, now):
        if self.live is not None:
            self.live.poll(self, w, now)
        due = [a for a in self.actions if a[0] <= now]
        if due:
            self.actions = [a for a in self.actions if a[0] > now]
            for _, fn, label, chapter, _ in due:
                fn()
                if label:
                    w.event(label, option=w.menu_option())
                if chapter:
                    w.chapter(chapter)
        if self.rest is not None:
            until, steps = self.rest
            if w.steps_total != steps:
                self.rest = None
                w.event("the rod moved while it had to rest")
                w.end("the rod moved")
            elif now >= until:
                self.rest = None
                w.event("the rod rested as long as it had to")
        if self.knob is not None:
            t0, t1, v0, v1 = self.knob
            value = ramp(now, t0, t1, v0, v1)
            # 0.5 % steps, as a hand on a potentiometer; the two ends are exact.
            if abs(value - w.knob_pct) >= 0.5 or (value in (0.0, 100.0) and w.knob_pct != value):
                w.set_knob(value)
            if now >= t1:
                self.knob = None
        if self.retry and now >= self.retry["at"]:
            if self.retry["left"] <= 0:
                w.event(f"gave up: the click was not registered ({self.retry['until']} did not start)")
                w.end("gave up")
            else:
                self.retry["left"] -= 1
                self.retry["at"] = now + self.retry["ms"]
                self.press(w, now + 200, self.retry["held"], RETRY_LABEL, times=self.retry["times"],
                           gap_ms=self.retry["gap"])
                self.actions.sort(key=lambda a: a[0])
        if (self.timeout_ms and self.fired_at is not None and self.cursor < len(self.steps)
                and now - self.fired_at > self.timeout_ms):
            w.event(f"gave up waiting for {self.steps[self.cursor]['after']}")
            w.end("gave up")
        if self.homing_failed_at is not None and now - self.homing_failed_at > 2000:
            w.end("homing failed")

    # -- live input (messages of the rad-live/1 protocol) -----------------------
    def live_input(self, w, now, msg):
        """Apply one {"type": "input", ...} message. Returns an error text or None."""
        try:
            if "knob" in msg:
                self._set_knob(w, float(msg["knob"]))
            if "encoder" in msg:
                delta = int(msg["encoder"])
                if not -1000 <= delta <= 1000:
                    return "encoder delta out of range"
                w.turn_encoder(delta)
            if "button" in msg:
                b = msg["button"]
                if b == "down":
                    self._listen(w, True)
                    w.set_button(1)
                elif b == "up":
                    w.set_button(0)
                    self._add(now + DISARM_LAG_MS, lambda: self._listen(w, False), keep=True)
                elif b in ("press", "long"):
                    self.press(w, now + 20, LONG_MS if b == "long" else int(msg.get("ms", PRESS_MS)))
                else:
                    return "button is down, up, press or long"
                self.actions.sort(key=lambda a: a[0])
        except (TypeError, ValueError) as e:
            return f"bad input: {e}"
        return None
